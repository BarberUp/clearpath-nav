import ARKit
import ClearPathCore
import SceneKit
import SwiftUI
import UIKit
import simd

/// Thread-safe extracted mesh data for a single `ARMeshAnchor` chunk, safe to pass across threads.
struct LiDARMeshChunk: Sendable {
    let id: UUID
    let packedVertices: [Float] // [x, y, z, ...]
    let packedColors: [Float]   // [r, g, b, a, ...]
    let indices: [UInt32]

    var vertexCount: Int { packedVertices.count / 3 }
    var triangleCount: Int { indices.count / 3 }

    static func extract(from anchor: ARMeshAnchor) -> LiDARMeshChunk? {
        let geometry = anchor.geometry
        let vertices = geometry.vertices
        let faces = geometry.faces
        let classification = geometry.classification
        guard vertices.count > 0, faces.count > 0, faces.indexCountPerPrimitive == 3 else { return nil }

        let transform = anchor.transform
        let vertBase = vertices.buffer.contents()
        let indexBase = faces.buffer.contents()
        let classBase = classification?.buffer.contents()

        var packedVerts: [Float] = []
        packedVerts.reserveCapacity(vertices.count * 3)
        for i in 0 ..< vertices.count {
            let offset = vertices.offset + i * vertices.stride
            let vx = vertBase.loadUnaligned(fromByteOffset: offset, as: Float.self)
            let vy = vertBase.loadUnaligned(fromByteOffset: offset + 4, as: Float.self)
            let vz = vertBase.loadUnaligned(fromByteOffset: offset + 8, as: Float.self)
            let w4 = transform * SIMD4<Float>(vx, vy, vz, 1.0)
            packedVerts.append(w4.x)
            packedVerts.append(w4.y)
            packedVerts.append(w4.z)
        }

        var vertColors = Array(repeating: SIMD4<Float>(0.62, 0.66, 0.72, 1.0), count: vertices.count)
        var triIndices: [UInt32] = []
        triIndices.reserveCapacity(faces.count * 3)

        for f in 0 ..< faces.count {
            let baseOffset = f * 3 * faces.bytesPerIndex
            let i0: UInt32
            let i1: UInt32
            let i2: UInt32
            if faces.bytesPerIndex == 4 {
                i0 = indexBase.loadUnaligned(fromByteOffset: baseOffset, as: UInt32.self)
                i1 = indexBase.loadUnaligned(fromByteOffset: baseOffset + 4, as: UInt32.self)
                i2 = indexBase.loadUnaligned(fromByteOffset: baseOffset + 8, as: UInt32.self)
            } else if faces.bytesPerIndex == 2 {
                i0 = UInt32(indexBase.loadUnaligned(fromByteOffset: baseOffset, as: UInt16.self))
                i1 = UInt32(indexBase.loadUnaligned(fromByteOffset: baseOffset + 2, as: UInt16.self))
                i2 = UInt32(indexBase.loadUnaligned(fromByteOffset: baseOffset + 4, as: UInt16.self))
            } else {
                continue
            }

            guard Int(i0) < vertices.count, Int(i1) < vertices.count, Int(i2) < vertices.count else { continue }
            triIndices.append(i0)
            triIndices.append(i1)
            triIndices.append(i2)

            if let classSource = classification, let cBase = classBase {
                let raw = cBase.loadUnaligned(fromByteOffset: classSource.offset + f * classSource.stride, as: UInt8.self)
                let color = Self.color(for: ARMeshClassification(rawValue: Int(raw)) ?? .none)
                vertColors[Int(i0)] = color
                vertColors[Int(i1)] = color
                vertColors[Int(i2)] = color
            }
        }

        var packedColors: [Float] = []
        packedColors.reserveCapacity(vertices.count * 4)
        for c in vertColors {
            packedColors.append(c.x)
            packedColors.append(c.y)
            packedColors.append(c.z)
            packedColors.append(c.w)
        }

        return LiDARMeshChunk(
            id: anchor.identifier,
            packedVertices: packedVerts,
            packedColors: packedColors,
            indices: triIndices
        )
    }

    private static func color(for kind: ARMeshClassification) -> SIMD4<Float> {
        switch kind {
        case .wall:    return SIMD4<Float>(0.95, 0.58, 0.24, 1.0) // Orange
        case .floor:   return SIMD4<Float>(0.18, 0.62, 0.64, 1.0) // Teal
        case .ceiling: return SIMD4<Float>(0.30, 0.36, 0.46, 1.0) // Slate
        case .table:   return SIMD4<Float>(0.96, 0.80, 0.25, 1.0) // Yellow
        case .seat:    return SIMD4<Float>(0.72, 0.38, 0.96, 1.0) // Purple
        case .door:    return SIMD4<Float>(0.24, 0.86, 0.48, 1.0) // Green
        case .window:  return SIMD4<Float>(0.28, 0.86, 0.98, 1.0) // Ice cyan
        case .none:    return SIMD4<Float>(0.62, 0.66, 0.72, 1.0) // Neutral gray
        @unknown default:
            return SIMD4<Float>(0.62, 0.66, 0.72, 1.0)
        }
    }
}

enum MeshCameraMode: String, CaseIterable {
    case phonePOV // Exact 1-to-1 live 6-DOF iPhone camera simulation
    case freeOrbit // Zero-roll turntable 1-finger orbit + 2-finger pan + pinch zoom
}

/// Manages the live incremental SceneKit 3D LiDAR mesh scene, 1-to-1 Phone POV camera simulation,
/// and zero-roll / zero-geometric-phase Free Orbit controls.
@MainActor
final class Live3DMeshController: ObservableObject {
    let scene = SCNScene()
    let cameraNode = SCNNode()

    @Published var isLiveUpdating: Bool = true
    @Published var cameraMode: MeshCameraMode = .phonePOV {
        didSet {
            userBeaconNode.isHidden = (cameraMode == .phonePOV)
            if cameraMode == .phonePOV {
                applyPhonePOVTransform()
            } else {
                snapOrbitFromCurrentPhonePose()
            }
        }
    }
    @Published var isWireframe: Bool = false {
        didSet {
            sharedMaterial.fillMode = isWireframe ? .lines : .fill
        }
    }
    @Published private(set) var totalTriangles: Int = 0
    @Published private(set) var chunkCount: Int = 0

    private let meshRootNode = SCNNode()
    private let pinsRootNode = SCNNode()
    private let userBeaconNode = SCNNode()
    private let sharedMaterial = SCNMaterial()

    private var chunkNodes: [UUID: SCNNode] = [:]
    private var chunkData: [UUID: LiDARMeshChunk] = [:]
    private var pinNodes: [UUID: SCNNode] = [:]

    // Live 6-DOF phone camera transform (ARKit landscape-right)
    private var latestARKitCameraTransform: simd_float4x4 = matrix_identity_float4x4
    private var latestUserPos = SIMD3<Float>(0, 1.1, 0)
    private var latestUserForward = SIMD3<Float>(0, 0, -1)

    // Zero-roll turntable camera state (pure yaw around world +Y, pitch around local +X -> zero holonomy!)
    private var target = SIMD3<Float>(0, 0.7, 0)
    private var yaw: Float = 0.0
    private var pitch: Float = -0.52
    private var distance: Float = 3.4

    init() {
        setupScene()
    }

    private func setupScene() {
        sharedMaterial.lightingModel = .blinn
        sharedMaterial.isDoubleSided = true
        sharedMaterial.fillMode = .fill

        scene.rootNode.addChildNode(meshRootNode)
        scene.rootNode.addChildNode(pinsRootNode)

        // User marker (shown in Free Orbit, hidden in Phone POV so it doesn't sit inside your eye)
        let sphere = SCNSphere(radius: 0.13)
        sphere.firstMaterial?.diffuse.contents = UIColor.white
        sphere.firstMaterial?.emission.contents = UIColor.cyan
        userBeaconNode.addChildNode(SCNNode(geometry: sphere))

        let cone = SCNCone(topRadius: 0.0, bottomRadius: 0.08, height: 0.26)
        cone.firstMaterial?.diffuse.contents = UIColor.cyan
        cone.firstMaterial?.emission.contents = UIColor.cyan.withAlphaComponent(0.6)
        let coneNode = SCNNode(geometry: cone)
        coneNode.eulerAngles = SCNVector3(-Float.pi / 2, 0, 0)
        coneNode.position = SCNVector3(0, 0, -0.20)
        userBeaconNode.addChildNode(coneNode)
        userBeaconNode.isHidden = true
        scene.rootNode.addChildNode(userBeaconNode)

        let ambient = SCNNode()
        ambient.light = SCNLight()
        ambient.light?.type = .ambient
        ambient.light?.intensity = 820
        scene.rootNode.addChildNode(ambient)

        let keyLight = SCNNode()
        keyLight.light = SCNLight()
        keyLight.light?.type = .directional
        keyLight.light?.intensity = 840
        keyLight.eulerAngles = SCNVector3(-Float.pi / 3, Float.pi / 4, 0)
        scene.rootNode.addChildNode(keyLight)

        // Match iPhone 13 Pro wide camera portrait vertical FOV (~62°) for true 1-to-1 Phone POV simulation.
        cameraNode.camera = SCNCamera()
        cameraNode.camera?.fieldOfView = 62.0
        cameraNode.camera?.zNear = 0.05
        cameraNode.camera?.zFar = 80.0
        scene.rootNode.addChildNode(cameraNode)
    }

    func seedInitialChunks(
        _ chunks: [LiDARMeshChunk],
        arkitCameraTransform: simd_float4x4,
        pins: [SavedPin]
    ) {
        clearMesh()
        latestARKitCameraTransform = arkitCameraTransform
        cameraMode = .phonePOV
        userBeaconNode.isHidden = true
        applyChunkUpdates(updated: chunks, removed: [])
        updateLivePhoneCamera(arkitCameraTransform)
        syncPins(pins)
    }

    func clearMesh() {
        for node in chunkNodes.values {
            node.removeFromParentNode()
        }
        chunkNodes.removeAll()
        chunkData.removeAll()
        totalTriangles = 0
        chunkCount = 0
    }

    func applyChunkUpdates(updated: [LiDARMeshChunk], removed: [UUID]) {
        guard isLiveUpdating else { return }

        for id in removed {
            chunkNodes[id]?.removeFromParentNode()
            chunkNodes.removeValue(forKey: id)
            chunkData.removeValue(forKey: id)
        }

        for chunk in updated {
            chunkData[chunk.id] = chunk
            if let existing = chunkNodes[chunk.id] {
                existing.geometry = makeGeometry(from: chunk)
            } else {
                let node = SCNNode(geometry: makeGeometry(from: chunk))
                meshRootNode.addChildNode(node)
                chunkNodes[chunk.id] = node
            }
        }

        chunkCount = chunkData.count
        totalTriangles = chunkData.values.reduce(0) { $0 + $1.triangleCount }
    }

    /// Updates the live 6-DOF iPhone camera transform every ARFrame so `Phone POV` matches reality 1-to-1!
    func updateLivePhoneCamera(_ arkitTransform: simd_float4x4) {
        latestARKitCameraTransform = arkitTransform
        if let basis = CorridorAnalyzer.cameraBasis(from: arkitTransform) {
            latestUserPos = basis.position
            latestUserForward = basis.horizontalForward
            userBeaconNode.position = SCNVector3(basis.position.x, basis.position.y, basis.position.z)
            let headingAngle = atan2(basis.horizontalForward.x, basis.horizontalForward.z)
            userBeaconNode.eulerAngles = SCNVector3(0, headingAngle + .pi, 0)
        }

        if cameraMode == .phonePOV {
            applyPhonePOVTransform()
        }
    }

    private func applyPhonePOVTransform() {
        cameraNode.simdTransform = IndoorPathfinder.portraitSceneKitCameraTransform(from: latestARKitCameraTransform)
    }

    func syncPins(_ pins: [SavedPin]) {
        let validIDs = Set(pins.map { $0.id })
        for (id, node) in pinNodes where !validIDs.contains(id) {
            node.removeFromParentNode()
            pinNodes.removeValue(forKey: id)
        }
        for pin in pins where pinNodes[pin.id] == nil {
            let holder = SCNNode()
            holder.position = SCNVector3(pin.x, pin.y, pin.z)

            let stem = SCNCylinder(radius: 0.02, height: 0.75)
            stem.firstMaterial?.diffuse.contents = UIColor.systemPink
            let stemNode = SCNNode(geometry: stem)
            stemNode.position = SCNVector3(0, 0.375, 0)
            holder.addChildNode(stemNode)

            let head = SCNSphere(radius: 0.11)
            head.firstMaterial?.diffuse.contents = UIColor.systemPink
            head.firstMaterial?.emission.contents = UIColor.systemPink.withAlphaComponent(0.55)
            let headNode = SCNNode(geometry: head)
            headNode.position = SCNVector3(0, 0.82, 0)
            holder.addChildNode(headNode)

            pinsRootNode.addChildNode(holder)
            pinNodes[pin.id] = holder
        }
    }

    // MARK: - Zero-Roll / Zero-Holonomy Free Orbit Gestures

    private func ensureOrbitMode() {
        if cameraMode != .freeOrbit {
            cameraMode = .freeOrbit
        }
    }

    private func snapOrbitFromCurrentPhonePose() {
        target = SIMD3<Float>(latestUserPos.x, latestUserPos.y - 0.35, latestUserPos.z) + latestUserForward * 1.2
        yaw = atan2(-latestUserForward.x, -latestUserForward.z)
        pitch = -0.45
        distance = 3.2
        applyOrbitTransform()
    }

    /// Pure world-vertical azimuth (dx) + pure local-horizontal pitch (dy): zero roll drift / zero geometric phase!
    func handleOrbit(dx: Float, dy: Float) {
        ensureOrbitMode()
        yaw -= dx * 0.0085
        pitch = max(-1.53, min(1.45, pitch - dy * 0.0075))
        applyOrbitTransform()
    }

    func handlePan(dx: Float, dy: Float) {
        ensureOrbitMode()
        let q = orbitOrientation()
        let camRight = q.act(SIMD3<Float>(1, 0, 0))
        let camUp = q.act(SIMD3<Float>(0, 1, 0))
        let scale = max(0.0014, distance * 0.0021)
        target -= camRight * dx * scale
        target += camUp * dy * scale
        applyOrbitTransform()
    }

    func handlePinch(scaleDelta: Float) {
        ensureOrbitMode()
        guard scaleDelta > 0.01 else { return }
        distance = max(0.55, min(28.0, distance / scaleDelta))
        applyOrbitTransform()
    }

    func handleDoubleTap() {
        if cameraMode == .freeOrbit {
            snapOrbitFromCurrentPhonePose()
        }
    }

    private func orbitOrientation() -> simd_quatf {
        let qYaw = simd_quatf(angle: yaw, axis: SIMD3<Float>(0, 1, 0))
        let qPitch = simd_quatf(angle: pitch, axis: SIMD3<Float>(1, 0, 0))
        return qYaw * qPitch
    }

    private func applyOrbitTransform() {
        let q = orbitOrientation()
        // Camera sits at +Z * distance in its rotated frame, looking directly at `target` along -Z with zero roll.
        let camPos = target + q.act(SIMD3<Float>(0, 0, distance))
        cameraNode.simdPosition = camPos
        cameraNode.simdOrientation = q
    }

    func exportOBJFile() -> URL? {
        guard totalTriangles > 0 else { return nil }
        var lines: [String] = []
        lines.append("# ClearPath iPhone LiDAR 3D Environment Mesh")
        lines.append("o ClearPathScan")

        var vertexBase: UInt32 = 1
        for chunk in chunkData.values {
            let vCount = chunk.vertexCount
            for i in 0 ..< vCount {
                let vi = i * 3
                let ci = i * 4
                lines.append(String(
                    format: "v %.4f %.4f %.4f %.3f %.3f %.3f",
                    chunk.packedVertices[vi], chunk.packedVertices[vi + 1], chunk.packedVertices[vi + 2],
                    chunk.packedColors[ci], chunk.packedColors[ci + 1], chunk.packedColors[ci + 2]
                ))
            }
            for t in stride(from: 0, to: chunk.indices.count, by: 3) {
                let a = chunk.indices[t] + vertexBase
                let b = chunk.indices[t + 1] + vertexBase
                let c = chunk.indices[t + 2] + vertexBase
                lines.append("f \(a) \(b) \(c)")
            }
            vertexBase += UInt32(vCount)
        }

        let url = FileManager.default.temporaryDirectory.appendingPathComponent("ClearPath-LiDAR-Scan.obj")
        do {
            try lines.joined(separator: "\n").write(to: url, atomically: true, encoding: .utf8)
            return url
        } catch {
            return nil
        }
    }

    private func makeGeometry(from chunk: LiDARMeshChunk) -> SCNGeometry {
        let vertData = chunk.packedVertices.withUnsafeBytes { Data($0) }
        let colorData = chunk.packedColors.withUnsafeBytes { Data($0) }

        let vertSource = SCNGeometrySource(
            data: vertData,
            semantic: .vertex,
            vectorCount: chunk.vertexCount,
            usesFloatComponents: true,
            componentsPerVector: 3,
            bytesPerComponent: MemoryLayout<Float>.size,
            dataOffset: 0,
            dataStride: MemoryLayout<Float>.size * 3
        )
        let colorSource = SCNGeometrySource(
            data: colorData,
            semantic: .color,
            vectorCount: chunk.vertexCount,
            usesFloatComponents: true,
            componentsPerVector: 4,
            bytesPerComponent: MemoryLayout<Float>.size,
            dataOffset: 0,
            dataStride: MemoryLayout<Float>.size * 4
        )
        let element = SCNGeometryElement(indices: chunk.indices, primitiveType: .triangles)
        let geometry = SCNGeometry(sources: [vertSource, colorSource], elements: [element])
        geometry.materials = [sharedMaterial]
        return geometry
    }
}

/// Interactive live 3D LiDAR viewer with:
/// - `Phone POV` (default): true 1-to-1 live 6-DOF simulation of the phone's orientation so you can judge scan quality as you walk.
/// - `Free Orbit`: zero-roll turntable 1-finger orbit + 2-finger pan + pinch zoom.
struct LiDARMeshViewerSheet: View {
    @Environment(\.dismiss) private var dismiss
    @ObservedObject var controller: Live3DMeshController
    @State private var exportedURL: URL?

    var body: some View {
        NavigationStack {
            ZStack(alignment: .bottom) {
                SceneKitLiveMeshView(controller: controller)
                    .ignoresSafeArea(edges: .bottom)

                if controller.totalTriangles == 0 {
                    VStack(spacing: 10) {
                        ProgressView()
                            .tint(.cyan)
                        Text("Building 3D LiDAR scan live...")
                            .font(.headline)
                        Text("Move your iPhone slowly around the room—walls and furniture will appear in real time.")
                            .font(.caption)
                            .foregroundStyle(.secondary)
                            .multilineTextAlignment(.center)
                            .padding(.horizontal, 28)
                    }
                    .padding(18)
                    .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 16))
                    .padding(.bottom, 120)
                }

                VStack(spacing: 8) {
                    Text(controller.cameraMode == .phonePOV
                         ? "Live 1:1 Phone Camera View · Touch to Orbit"
                         : "1-finger: Orbit (level) · 2-finger: Pan · Pinch: Zoom")
                        .font(.caption2)
                        .foregroundStyle(.white.opacity(0.82))
                        .padding(.horizontal, 12)
                        .padding(.vertical, 4)
                        .background(.ultraThinMaterial, in: Capsule())

                    ScrollView(.horizontal, showsIndicators: false) {
                        HStack(spacing: 10) {
                            legendDot("Wall", .orange)
                            legendDot("Floor", .teal)
                            legendDot("Door", .green)
                            legendDot("Window", .cyan)
                            legendDot("Seat", .purple)
                            legendDot("Table", .yellow)
                            legendDot("Pin", .pink)
                        }
                        .padding(.horizontal, 12)
                        .padding(.vertical, 5)
                    }
                    .background(.ultraThinMaterial, in: Capsule())

                    HStack(spacing: 8) {
                        Button {
                            controller.cameraMode = (controller.cameraMode == .phonePOV) ? .freeOrbit : .phonePOV
                        } label: {
                            Label(controller.cameraMode == .phonePOV ? "Phone POV" : "Free Orbit",
                                  systemImage: controller.cameraMode == .phonePOV ? "iphone.radiowaves.left.and.right" : "rotate.3d")
                                .font(.caption.weight(.bold))
                                .padding(.horizontal, 11)
                                .padding(.vertical, 8)
                                .background(controller.cameraMode == .phonePOV ? Color.cyan : Color.white.opacity(0.18), in: Capsule())
                                .foregroundStyle(controller.cameraMode == .phonePOV ? .black : .white)
                        }

                        Button {
                            controller.isLiveUpdating.toggle()
                        } label: {
                            Label(controller.isLiveUpdating ? "Live" : "Frozen",
                                  systemImage: controller.isLiveUpdating ? "dot.radiowaves.left.and.right" : "snowflake")
                                .font(.caption.weight(.bold))
                                .padding(.horizontal, 11)
                                .padding(.vertical, 8)
                                .background(controller.isLiveUpdating ? Color.green.opacity(0.85) : Color.white.opacity(0.18), in: Capsule())
                                .foregroundStyle(controller.isLiveUpdating ? .black : .white)
                        }

                        Button {
                            controller.isWireframe.toggle()
                        } label: {
                            Image(systemName: controller.isWireframe ? "cube.fill" : "cube.transparent")
                                .font(.caption.weight(.bold))
                                .padding(.horizontal, 11)
                                .padding(.vertical, 8)
                                .background(.ultraThinMaterial, in: Capsule())
                                .foregroundStyle(.white)
                        }
                        .accessibilityLabel(controller.isWireframe ? "Switch to solid" : "Switch to wireframe")

                        if let url = exportedURL {
                            ShareLink(item: url) {
                                Label("Share OBJ", systemImage: "square.and.arrow.up")
                                    .font(.caption.weight(.bold))
                                    .padding(.horizontal, 11)
                                    .padding(.vertical, 8)
                                    .background(Color.cyan, in: Capsule())
                                    .foregroundStyle(.black)
                            }
                        } else {
                            Button {
                                exportedURL = controller.exportOBJFile()
                            } label: {
                                Label("OBJ", systemImage: "square.and.arrow.up")
                                    .font(.caption.weight(.semibold))
                                    .padding(.horizontal, 11)
                                    .padding(.vertical, 8)
                                    .background(.ultraThinMaterial, in: Capsule())
                                    .foregroundStyle(.white)
                            }
                        }
                    }
                }
                .padding(.horizontal, 12)
                .padding(.bottom, 12)
            }
            .navigationTitle("3D LiDAR (\(controller.totalTriangles.formatted()) tris)")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .confirmationAction) {
                    Button("Done") { dismiss() }
                }
            }
        }
    }

    private func legendDot(_ name: String, _ color: Color) -> some View {
        HStack(spacing: 4) {
            Circle()
                .fill(color)
                .frame(width: 8, height: 8)
            Text(name)
                .font(.caption2.weight(.semibold))
                .foregroundStyle(.white)
        }
    }
}

private struct SceneKitLiveMeshView: UIViewRepresentable {
    let controller: Live3DMeshController

    func makeCoordinator() -> GestureCoordinator {
        GestureCoordinator(controller: controller)
    }

    func makeUIView(context: Context) -> SCNView {
        let view = SCNView()
        view.scene = controller.scene
        view.pointOfView = controller.cameraNode
        view.backgroundColor = UIColor(red: 0.04, green: 0.06, blue: 0.09, alpha: 1.0)
        view.allowsCameraControl = false
        view.autoenablesDefaultLighting = false
        view.antialiasingMode = .multisampling4X

        let coord = context.coordinator

        let orbitPan = UIPanGestureRecognizer(target: coord, action: #selector(GestureCoordinator.handleOrbit(_:)))
        orbitPan.minimumNumberOfTouches = 1
        orbitPan.maximumNumberOfTouches = 1
        orbitPan.delegate = coord
        view.addGestureRecognizer(orbitPan)

        let twoFingerPan = UIPanGestureRecognizer(target: coord, action: #selector(GestureCoordinator.handlePan(_:)))
        twoFingerPan.minimumNumberOfTouches = 2
        twoFingerPan.maximumNumberOfTouches = 2
        twoFingerPan.delegate = coord
        view.addGestureRecognizer(twoFingerPan)

        let pinch = UIPinchGestureRecognizer(target: coord, action: #selector(GestureCoordinator.handlePinch(_:)))
        pinch.delegate = coord
        view.addGestureRecognizer(pinch)

        let doubleTap = UITapGestureRecognizer(target: coord, action: #selector(GestureCoordinator.handleDoubleTap(_:)))
        doubleTap.numberOfTapsRequired = 2
        view.addGestureRecognizer(doubleTap)

        return view
    }

    func updateUIView(_ uiView: SCNView, context: Context) {}

    final class GestureCoordinator: NSObject, UIGestureRecognizerDelegate {
        private let controller: Live3DMeshController
        private var lastOrbitPoint: CGPoint = .zero
        private var lastPanPoint: CGPoint = .zero
        private var lastPinchScale: CGFloat = 1.0

        init(controller: Live3DMeshController) {
            self.controller = controller
        }

        @objc func handleOrbit(_ gr: UIPanGestureRecognizer) {
            let pt = gr.location(in: gr.view)
            switch gr.state {
            case .began:
                lastOrbitPoint = pt
            case .changed:
                let dx = Float(pt.x - lastOrbitPoint.x)
                let dy = Float(pt.y - lastOrbitPoint.y)
                lastOrbitPoint = pt
                Task { @MainActor [weak self] in
                    self?.controller.handleOrbit(dx: dx, dy: dy)
                }
            default:
                break
            }
        }

        @objc func handlePan(_ gr: UIPanGestureRecognizer) {
            let pt = gr.location(in: gr.view)
            switch gr.state {
            case .began:
                lastPanPoint = pt
            case .changed:
                let dx = Float(pt.x - lastPanPoint.x)
                let dy = Float(pt.y - lastPanPoint.y)
                lastPanPoint = pt
                Task { @MainActor [weak self] in
                    self?.controller.handlePan(dx: dx, dy: dy)
                }
            default:
                break
            }
        }

        @objc func handlePinch(_ gr: UIPinchGestureRecognizer) {
            switch gr.state {
            case .began:
                lastPinchScale = gr.scale
            case .changed:
                let delta = Float(gr.scale / max(0.01, lastPinchScale))
                lastPinchScale = gr.scale
                Task { @MainActor [weak self] in
                    self?.controller.handlePinch(scaleDelta: delta)
                }
            default:
                break
            }
        }

        @objc func handleDoubleTap(_ gr: UITapGestureRecognizer) {
            Task { @MainActor [weak self] in
                self?.controller.handleDoubleTap()
            }
        }

        func gestureRecognizer(
            _ gestureRecognizer: UIGestureRecognizer,
            shouldRecognizeSimultaneouslyWith otherGestureRecognizer: UIGestureRecognizer
        ) -> Bool {
            let isPinchA = gestureRecognizer is UIPinchGestureRecognizer
            let isPinchB = otherGestureRecognizer is UIPinchGestureRecognizer
            if isPinchA || isPinchB {
                let other = isPinchA ? otherGestureRecognizer : gestureRecognizer
                if let pan = other as? UIPanGestureRecognizer, pan.minimumNumberOfTouches == 2 {
                    return true
                }
            }
            return false
        }
    }
}
