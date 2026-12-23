import ARKit
import SceneKit
import SwiftUI
import simd

/// Thread-safe snapshot of reconstructed 3D LiDAR mesh geometry extracted from `ARMeshAnchor`s.
struct LiDARMeshSnapshot: Identifiable {
    struct MeshChunk {
        let vertices: [SIMD3<Float>]
        let colors: [SIMD4<Float>]
        let indices: [UInt32]
    }

    let id = UUID()
    let chunks: [MeshChunk]
    let userPosition: SIMD3<Float>
    let userForward: SIMD3<Float>
    let totalVertices: Int
    let totalTriangles: Int

    /// Extracts world-space triangles and classification colors from live `ARMeshAnchor`s safely.
    static func capture(
        from meshAnchors: [ARMeshAnchor],
        userPosition: SIMD3<Float>,
        userForward: SIMD3<Float>
    ) -> LiDARMeshSnapshot {
        var chunks: [MeshChunk] = []
        chunks.reserveCapacity(meshAnchors.count)
        var vertSum = 0
        var triSum = 0

        for anchor in meshAnchors {
            let geometry = anchor.geometry
            let vertices = geometry.vertices
            let faces = geometry.faces
            let classification = geometry.classification
            guard vertices.count > 0, faces.count > 0, faces.indexCountPerPrimitive == 3 else { continue }

            let transform = anchor.transform
            let vertBase = vertices.buffer.contents()
            let indexBase = faces.buffer.contents()
            let classBase = classification?.buffer.contents()

            var worldVerts: [SIMD3<Float>] = []
            worldVerts.reserveCapacity(vertices.count)
            for i in 0 ..< vertices.count {
                let offset = vertices.offset + i * vertices.stride
                let vx = vertBase.loadUnaligned(fromByteOffset: offset, as: Float.self)
                let vy = vertBase.loadUnaligned(fromByteOffset: offset + 4, as: Float.self)
                let vz = vertBase.loadUnaligned(fromByteOffset: offset + 8, as: Float.self)
                let w4 = transform * SIMD4<Float>(vx, vy, vz, 1.0)
                worldVerts.append(SIMD3<Float>(w4.x, w4.y, w4.z))
            }

            // Initialize vertex colors to neutral gray, then paint by triangle ARMeshClassification.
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

            vertSum += worldVerts.count
            triSum += triIndices.count / 3
            chunks.append(MeshChunk(vertices: worldVerts, colors: vertColors, indices: triIndices))
        }

        return LiDARMeshSnapshot(
            chunks: chunks,
            userPosition: userPosition,
            userForward: userForward,
            totalVertices: vertSum,
            totalTriangles: triSum
        )
    }

    /// Exports the captured 3D LiDAR mesh as a standard Wavefront `.obj` file with per-vertex colors.
    func exportOBJFile() -> URL? {
        guard totalTriangles > 0 else { return nil }
        var lines: [String] = []
        lines.reserveCapacity(totalVertices + totalTriangles + 4)
        lines.append("# ClearPath iPhone LiDAR 3D Environment Mesh")
        lines.append("o ClearPathScan")

        var vertexBaseIndex: UInt32 = 1 // OBJ indices are 1-based
        for chunk in chunks {
            for i in 0 ..< chunk.vertices.count {
                let v = chunk.vertices[i]
                let c = chunk.colors[i]
                lines.append(String(format: "v %.4f %.4f %.4f %.3f %.3f %.3f", v.x, v.y, v.z, c.x, c.y, c.z))
            }
            for t in stride(from: 0, to: chunk.indices.count, by: 3) {
                let a = chunk.indices[t] + vertexBaseIndex
                let b = chunk.indices[t + 1] + vertexBaseIndex
                let c = chunk.indices[t + 2] + vertexBaseIndex
                lines.append("f \(a) \(b) \(c)")
            }
            vertexBaseIndex += UInt32(chunk.vertices.count)
        }

        let url = FileManager.default.temporaryDirectory.appendingPathComponent("ClearPath-LiDAR-Scan.obj")
        do {
            try lines.joined(separator: "\n").write(to: url, atomically: true, encoding: .utf8)
            return url
        } catch {
            return nil
        }
    }

    private static func color(for kind: ARMeshClassification) -> SIMD4<Float> {
        switch kind {
        case .wall:    return SIMD4<Float>(0.95, 0.58, 0.24, 1.0) // Warm orange
        case .floor:   return SIMD4<Float>(0.18, 0.62, 0.64, 1.0) // Teal
        case .ceiling: return SIMD4<Float>(0.30, 0.36, 0.46, 1.0) // Slate
        case .table:   return SIMD4<Float>(0.96, 0.80, 0.25, 1.0) // Amber
        case .seat:    return SIMD4<Float>(0.72, 0.38, 0.96, 1.0) // Purple (soft)
        case .door:    return SIMD4<Float>(0.24, 0.86, 0.48, 1.0) // Bright green
        case .window:  return SIMD4<Float>(0.28, 0.86, 0.98, 1.0) // Ice cyan
        case .none:    return SIMD4<Float>(0.62, 0.66, 0.72, 1.0) // Neutral gray
        @unknown default:
            return SIMD4<Float>(0.62, 0.66, 0.72, 1.0)
        }
    }
}

/// Interactive 3D SceneKit viewer for inspecting, orbiting, and exporting the live LiDAR mesh.
struct LiDARMeshViewerSheet: View {
    @Environment(\.dismiss) private var dismiss
    @State var meshSnapshot: LiDARMeshSnapshot
    let onRefresh: () -> LiDARMeshSnapshot

    @State private var wireframe = false
    @State private var exportedURL: URL?

    var body: some View {
        NavigationStack {
            ZStack(alignment: .bottom) {
                if meshSnapshot.totalTriangles == 0 {
                    VStack(spacing: 12) {
                        Image(systemName: "cube.transparent")
                            .font(.system(size: 48))
                            .foregroundStyle(.secondary)
                        Text("No 3D LiDAR mesh scanned yet")
                            .font(.headline)
                        Text("Close this sheet and move your iPhone slowly around the room for a few seconds, then tap the 3D button again.")
                            .font(.subheadline)
                            .foregroundStyle(.secondary)
                            .multilineTextAlignment(.center)
                            .padding(.horizontal, 28)
                    }
                    .frame(maxWidth: .infinity, maxHeight: .infinity)
                    .background(Color(red: 0.04, green: 0.06, blue: 0.09))
                } else {
                    SceneKitMeshView(snapshot: meshSnapshot, wireframe: wireframe)
                        .ignoresSafeArea(edges: .bottom)

                    // Compact floating legend & controls
                    VStack(spacing: 8) {
                        ScrollView(.horizontal, showsIndicators: false) {
                            HStack(spacing: 10) {
                                legendDot("Wall", .orange)
                                legendDot("Floor", .teal)
                                legendDot("Door", .green)
                                legendDot("Window", .cyan)
                                legendDot("Seat", .purple)
                                legendDot("Table", .yellow)
                                legendDot("You", .white)
                            }
                            .padding(.horizontal, 12)
                            .padding(.vertical, 6)
                        }
                        .background(.ultraThinMaterial, in: Capsule())

                        HStack(spacing: 10) {
                            Text("\(meshSnapshot.totalTriangles.formatted()) tris")
                                .font(.caption.monospacedDigit().weight(.semibold))
                                .foregroundStyle(.white.opacity(0.85))
                                .padding(.horizontal, 10)
                                .padding(.vertical, 8)
                                .background(.ultraThinMaterial, in: Capsule())

                            Button {
                                wireframe.toggle()
                            } label: {
                                Label(wireframe ? "Solid" : "Wireframe", systemImage: wireframe ? "cube.fill" : "cube.transparent")
                                    .font(.caption.weight(.semibold))
                                    .padding(.horizontal, 12)
                                    .padding(.vertical, 8)
                                    .background(.ultraThinMaterial, in: Capsule())
                                    .foregroundStyle(.white)
                            }

                            Button {
                                meshSnapshot = onRefresh()
                                exportedURL = meshSnapshot.exportOBJFile()
                            } label: {
                                Label("Refresh", systemImage: "arrow.clockwise")
                                    .font(.caption.weight(.semibold))
                                    .padding(.horizontal, 12)
                                    .padding(.vertical, 8)
                                    .background(.ultraThinMaterial, in: Capsule())
                                    .foregroundStyle(.mint)
                            }

                            if let url = exportedURL {
                                ShareLink(item: url) {
                                    Label("OBJ", systemImage: "square.and.arrow.up")
                                        .font(.caption.weight(.bold))
                                        .padding(.horizontal, 12)
                                        .padding(.vertical, 8)
                                        .background(Color.cyan, in: Capsule())
                                        .foregroundStyle(.black)
                                }
                            }
                        }
                    }
                    .padding(.horizontal, 12)
                    .padding(.bottom, 14)
                }
            }
            .navigationTitle("3D LiDAR Environment")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .confirmationAction) {
                    Button("Done") { dismiss() }
                }
            }
            .onAppear {
                if exportedURL == nil {
                    exportedURL = meshSnapshot.exportOBJFile()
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

private struct SceneKitMeshView: UIViewRepresentable {
    let snapshot: LiDARMeshSnapshot
    let wireframe: Bool

    func makeCoordinator() -> Coordinator {
        Coordinator()
    }

    func makeUIView(context: Context) -> SCNView {
        let view = SCNView()
        view.backgroundColor = UIColor(red: 0.04, green: 0.06, blue: 0.09, alpha: 1.0)
        view.allowsCameraControl = true
        view.autoenablesDefaultLighting = false
        view.antialiasingMode = .multisampling4X
        rebuildScene(in: view, coordinator: context.coordinator)
        return view
    }

    func updateUIView(_ uiView: SCNView, context: Context) {
        if context.coordinator.lastSnapshotID != snapshot.id {
            rebuildScene(in: uiView, coordinator: context.coordinator)
        }
        context.coordinator.meshMaterial?.fillMode = wireframe ? .lines : .fill
    }

    private func rebuildScene(in view: SCNView, coordinator: Coordinator) {
        coordinator.lastSnapshotID = snapshot.id

        let scene = SCNScene()

        // Pack all chunks into one combined SCNGeometry for smooth 60 FPS orbiting.
        var packedVerts: [Float] = []
        var packedColors: [Float] = []
        var packedIndices: [UInt32] = []
        packedVerts.reserveCapacity(snapshot.totalVertices * 3)
        packedColors.reserveCapacity(snapshot.totalVertices * 4)
        packedIndices.reserveCapacity(snapshot.totalTriangles * 3)

        var baseVertex: UInt32 = 0
        for chunk in snapshot.chunks {
            for v in chunk.vertices {
                packedVerts.append(v.x)
                packedVerts.append(v.y)
                packedVerts.append(v.z)
            }
            for c in chunk.colors {
                packedColors.append(c.x)
                packedColors.append(c.y)
                packedColors.append(c.z)
                packedColors.append(c.w)
            }
            for idx in chunk.indices {
                packedIndices.append(idx + baseVertex)
            }
            baseVertex += UInt32(chunk.vertices.count)
        }

        if !packedIndices.isEmpty {
            let vertData = packedVerts.withUnsafeBytes { Data($0) }
            let colorData = packedColors.withUnsafeBytes { Data($0) }

            let vertSource = SCNGeometrySource(
                data: vertData,
                semantic: .vertex,
                vectorCount: snapshot.totalVertices,
                usesFloatComponents: true,
                componentsPerVector: 3,
                bytesPerComponent: MemoryLayout<Float>.size,
                dataOffset: 0,
                dataStride: MemoryLayout<Float>.size * 3
            )
            let colorSource = SCNGeometrySource(
                data: colorData,
                semantic: .color,
                vectorCount: snapshot.totalVertices,
                usesFloatComponents: true,
                componentsPerVector: 4,
                bytesPerComponent: MemoryLayout<Float>.size,
                dataOffset: 0,
                dataStride: MemoryLayout<Float>.size * 4
            )
            let element = SCNGeometryElement(indices: packedIndices, primitiveType: .triangles)

            let geometry = SCNGeometry(sources: [vertSource, colorSource], elements: [element])
            let material = SCNMaterial()
            material.lightingModel = .blinn
            material.isDoubleSided = true
            material.fillMode = wireframe ? .lines : .fill
            geometry.materials = [material]
            coordinator.meshMaterial = material

            let meshNode = SCNNode(geometry: geometry)
            scene.rootNode.addChildNode(meshNode)
        }

        // Add user marker sphere at live camera position
        let userSphere = SCNSphere(radius: 0.14)
        userSphere.firstMaterial?.diffuse.contents = UIColor.white
        userSphere.firstMaterial?.emission.contents = UIColor.cyan
        let userNode = SCNNode(geometry: userSphere)
        userNode.position = SCNVector3(snapshot.userPosition.x, snapshot.userPosition.y, snapshot.userPosition.z)
        scene.rootNode.addChildNode(userNode)

        // Lighting
        let ambient = SCNNode()
        ambient.light = SCNLight()
        ambient.light?.type = .ambient
        ambient.light?.intensity = 780
        scene.rootNode.addChildNode(ambient)

        let keyLight = SCNNode()
        keyLight.light = SCNLight()
        keyLight.light?.type = .directional
        keyLight.light?.intensity = 850
        keyLight.eulerAngles = SCNVector3(-Float.pi / 3, Float.pi / 4, 0)
        scene.rootNode.addChildNode(keyLight)

        // Initial elevated 3/4 orbit camera positioned behind user looking into the room
        let cameraNode = SCNNode()
        cameraNode.camera = SCNCamera()
        cameraNode.camera?.zNear = 0.05
        cameraNode.camera?.zFar = 60.0
        let f = simd_length(snapshot.userForward) > 0.01 ? simd_normalize(snapshot.userForward) : SIMD3<Float>(0, 0, -1)
        let camPos = snapshot.userPosition - f * 3.4 + SIMD3<Float>(0, 2.4, 0)
        cameraNode.position = SCNVector3(camPos.x, camPos.y, camPos.z)
        cameraNode.look(at: SCNVector3(snapshot.userPosition.x, snapshot.userPosition.y - 0.3, snapshot.userPosition.z))
        scene.rootNode.addChildNode(cameraNode)

        view.scene = scene
        view.pointOfView = cameraNode
    }

    final class Coordinator {
        var lastSnapshotID: UUID?
        var meshMaterial: SCNMaterial?
    }
}
