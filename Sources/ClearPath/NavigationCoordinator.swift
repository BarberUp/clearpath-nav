import ARKit
import ClearPathCore
import Combine
import Foundation
import UIKit
import Vision

/// Snapshot captured at the exact instant the user initiates a swipe-down object correction,
/// before tilting the phone to type.
struct PendingObjectCorrection: Identifiable {
    let id = UUID()
    let worldPoint: SIMD3<Float>
    let distanceMeters: Float
    let currentDescription: String
    let initialName: String
    let initialHardness: SurfaceHardness
    let featurePrint: VNFeaturePrintObservation?
}

/// Background ARSessionDelegate that runs strictly on a dedicated serial queue.
/// Fuses LiDAR depth, ARKit mesh labels, Apple Vision recognition, and the live 2D EnvironmentMapStore.
private final class LiDARSessionProcessor: NSObject, ARSessionDelegate {
    let queue = DispatchQueue(label: "com.clearpath.lidar.processing", qos: .userInteractive)

    private let analyzer = CorridorAnalyzer()
    private let meshTracker = MeshClassifierTracker()
    private let visionRecognizer = VisionObjectRecognizer()
    private let mapStore = EnvironmentMapStore()

    private var lastFrameTimestamp: TimeInterval = 0
    private var lastMapPublishTimestamp: TimeInterval = 0
    private var latestCameraY: Float = 1.18
    private var latestBasis: CameraHeadingBasis?

    var onSnapshot: ((SpatialSnapshot) -> Void)?
    var onMapSnapshot: ((MapRenderSnapshot) -> Void)?
    var onInterruptionChanged: ((Bool) -> Void)?

    func resetFloorCalibration() {
        queue.async { [weak self] in
            self?.analyzer.resetFloorCalibration()
            self?.meshTracker.reset()
        }
    }

    func clearMap() {
        queue.async { [weak self] in
            guard let self else { return }
            self.mapStore.reset()
            self.visionRecognizer.reset()
            self.onMapSnapshot?(self.mapStore.renderSnapshot())
        }
    }

    func latestCenterFeaturePrint() -> VNFeaturePrintObservation? {
        visionRecognizer.snapshotLatestCenterFeaturePrint()
    }

    func fallbackPointAhead(distance: Float = 1.2) -> SIMD3<Float> {
        if let basis = latestBasis {
            return basis.position + basis.horizontalForward * distance - SIMD3<Float>(0, 0.15, 0)
        }
        return SIMD3<Float>(0, 1.0, -distance)
    }

    func commitUserCorrection(
        at worldPoint: SIMD3<Float>,
        floorLevel: Int,
        name: String,
        materialDescriptor: String?,
        hardness: SurfaceHardness,
        featurePrint: VNFeaturePrintObservation?
    ) {
        queue.async { [weak self] in
            guard let self else { return }
            let identity = ObjectIdentity(
                name: name,
                materialDescriptor: materialDescriptor,
                hardness: hardness,
                isUserCorrected: true
            )
            self.mapStore.recordUserCorrection(
                at: worldPoint,
                floorLevel: floorLevel,
                name: name,
                materialDescriptor: materialDescriptor,
                hardness: hardness
            )
            if let fp = featurePrint {
                self.visionRecognizer.learnVisualObject(featurePrint: fp, identity: identity)
            }
            self.onMapSnapshot?(self.mapStore.renderSnapshot())
        }
    }

    func exportMapJSON() -> Data? {
        mapStore.exportJSON()
    }

    func importMapJSON(_ data: Data) -> Bool {
        let ok = mapStore.importJSON(data)
        if ok {
            onMapSnapshot?(mapStore.renderSnapshot())
        }
        return ok
    }

    func session(_ session: ARSession, didAdd anchors: [ARAnchor]) {
        handleAnchors(anchors)
    }

    func session(_ session: ARSession, didUpdate anchors: [ARAnchor]) {
        handleAnchors(anchors)
    }

    func session(_ session: ARSession, didRemove anchors: [ARAnchor]) {
        meshTracker.removeAnchors(anchors)
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        let timestamp = frame.timestamp
        guard timestamp - lastFrameTimestamp >= 0.060 else { return }
        lastFrameTimestamp = timestamp

        guard let depthData = frame.smoothedSceneDepth ?? frame.sceneDepth else { return }
        guard let basis = CorridorAnalyzer.cameraBasis(from: frame.camera.transform) else { return }

        latestCameraY = basis.position.y
        latestBasis = basis

        let trackingGood: Bool
        if case .normal = frame.camera.trackingState {
            trackingGood = true
        } else {
            trackingGood = false
        }

        // 1. Vision person detection (~5.5 Hz) fused with LiDAR torso depth.
        let detectedPeople = visionRecognizer.detectPeopleIfNeeded(
            capturedImage: frame.capturedImage,
            depthData: depthData,
            intrinsics: frame.camera.intrinsics,
            cameraTransform: frame.camera.transform,
            basis: basis,
            timestamp: timestamp
        )

        // 2. Unproject subsampled LiDAR depth pixels into gravity-aligned 3D space.
        let points = extractWorldPoints(
            depthData: depthData,
            capturedImage: frame.capturedImage,
            intrinsics: frame.camera.intrinsics,
            cameraTransform: frame.camera.transform
        )

        // 3. Analyze corridor with priority: User Spatial Corrections > Vision Learned/Labels > ARKit Mesh.
        let snapshot = analyzer.analyze(
            worldPoints: points,
            basis: basis,
            timestamp: timestamp,
            surfaceLookup: { [weak self] pt in
                self?.meshTracker.lookupSurface(near: pt) ?? .unknown
            },
            identityLookup: { [weak self] pt, meshKind in
                guard let self else {
                    return ObjectIdentity(name: meshKind.spokenNoun, hardness: meshKind.defaultHardness)
                }
                if let mapped = self.mapStore.lookupObject(near: pt) {
                    return mapped
                }
                return self.visionRecognizer.lookupIdentity(near: pt, meshKind: meshKind, timestamp: timestamp)
            },
            detectedPeople: detectedPeople,
            trackingGood: trackingGood
        )

        // 4. Periodically classify nearest obstacle & capture center visual fingerprint for user learning.
        visionRecognizer.classifyAndLearnIfNeeded(
            snapshot: snapshot,
            capturedImage: frame.capturedImage,
            intrinsics: frame.camera.intrinsics,
            cameraTransform: frame.camera.transform,
            timestamp: timestamp,
            onNewIdentity: { [weak self] worldPt, identity in
                self?.mapStore.upsertAutoObject(at: worldPt, floorLevel: snapshot.floorLevel, identity: identity)
            }
        )

        // 5. Continuously build the self-healing 2D occupancy floorplan (ray-carving + strict person exclusion).
        if trackingGood {
            let floorY = snapshot.estimatedFloorY ?? (basis.position.y - analyzer.config.defaultCameraHeightMeters)
            mapStore.ingestFrame(
                worldPoints: points,
                basis: basis,
                floorY: floorY,
                floorLevel: snapshot.floorLevel,
                detectedPeople: detectedPeople,
                hardnessForPoint: { [weak self] pt in
                    guard let self else { return .unknown }
                    let meshKind = self.meshTracker.lookupSurface(near: pt, maxRadiusMeters: 0.40)
                    return self.visionRecognizer.lookupIdentity(near: pt, meshKind: meshKind, timestamp: timestamp).hardness
                }
            )

            // Publish map snapshots to UI at ~10 Hz so heading-up rotation feels smooth and instantaneous.
            if timestamp - lastMapPublishTimestamp >= 0.10 {
                lastMapPublishTimestamp = timestamp
                onMapSnapshot?(mapStore.renderSnapshot())
            }
        }

        onSnapshot?(snapshot)
    }

    func sessionWasInterrupted(_ session: ARSession) {
        onInterruptionChanged?(true)
    }

    func sessionInterruptionEnded(_ session: ARSession) {
        onInterruptionChanged?(false)
    }

    private func handleAnchors(_ anchors: [ARAnchor]) {
        var meshAnchors: [ARMeshAnchor] = []
        for anchor in anchors {
            if let mesh = anchor as? ARMeshAnchor {
                meshAnchors.append(mesh)
            } else if let plane = anchor as? ARPlaneAnchor, plane.alignment == .horizontal {
                let planeY = plane.transform.columns.3.y
                analyzer.updateFloorPlaneY(
                    planeY,
                    isExplicitFloor: plane.classification == .floor,
                    cameraY: latestCameraY
                )
            }
        }
        if !meshAnchors.isEmpty {
            meshTracker.update(meshAnchors: meshAnchors)
        }
    }

    private func extractWorldPoints(
        depthData: ARDepthData,
        capturedImage: CVPixelBuffer,
        intrinsics: simd_float3x3,
        cameraTransform: simd_float4x4
    ) -> [SIMD3<Float>] {
        let depthMap = depthData.depthMap
        let confidenceMap = depthData.confidenceMap

        let depthWidth = CVPixelBufferGetWidth(depthMap)
        let depthHeight = CVPixelBufferGetHeight(depthMap)
        let imageWidth = CVPixelBufferGetWidth(capturedImage)
        let imageHeight = CVPixelBufferGetHeight(capturedImage)

        CVPixelBufferLockBaseAddress(depthMap, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(depthMap, .readOnly) }

        if let conf = confidenceMap {
            CVPixelBufferLockBaseAddress(conf, .readOnly)
        }
        defer {
            if let conf = confidenceMap {
                CVPixelBufferUnlockBaseAddress(conf, .readOnly)
            }
        }

        guard let depthBase = CVPixelBufferGetBaseAddress(depthMap) else { return [] }
        let depthBytesPerRow = CVPixelBufferGetBytesPerRow(depthMap)

        let confBase = confidenceMap.flatMap { CVPixelBufferGetBaseAddress($0) }
        let confBytesPerRow = confidenceMap.map { CVPixelBufferGetBytesPerRow($0) } ?? 0

        let step = 3
        var worldPoints: [SIMD3<Float>] = []
        worldPoints.reserveCapacity((depthWidth / step + 1) * (depthHeight / step + 1))

        for dv in stride(from: 0, to: depthHeight, by: step) {
            let depthRow = depthBase.advanced(by: dv * depthBytesPerRow).assumingMemoryBound(to: Float32.self)
            let confRow = confBase?.advanced(by: dv * confBytesPerRow).assumingMemoryBound(to: UInt8.self)

            for du in stride(from: 0, to: depthWidth, by: step) {
                if let cRow = confRow, Int(cRow[du]) == ARConfidenceLevel.low.rawValue {
                    continue
                }
                let depth = depthRow[du]
                guard depth.isFinite, depth >= 0.25, depth <= 4.5 else { continue }

                let worldPt = CorridorAnalyzer.unprojectDepthPixel(
                    du: du,
                    dv: dv,
                    depthWidth: depthWidth,
                    depthHeight: depthHeight,
                    imageWidth: imageWidth,
                    imageHeight: imageHeight,
                    depthMeters: depth,
                    intrinsics: intrinsics,
                    cameraTransform: cameraTransform
                )
                worldPoints.append(worldPt)
            }
        }

        return worldPoints
    }
}

/// Orchestrates ARKit LiDAR capture, live 2D mapping, Vision recognition, user object teaching, and stereo audio.
@MainActor
final class NavigationCoordinator: ObservableObject {
    @Published private(set) var snapshot: SpatialSnapshot = .empty
    @Published private(set) var mapSnapshot: MapRenderSnapshot = .empty
    @Published private(set) var isRunning: Bool = false
    @Published private(set) var isPaused: Bool = false
    @Published var feedbackMode: FeedbackMode = .sonarOnly
    @Published var isHeadingUpMap: Bool = true
    @Published var pendingCorrection: PendingObjectCorrection?
    @Published private(set) var isHeadphonesConnected: Bool = false
    @Published private(set) var hardwareSupported: Bool = true
    @Published private(set) var statusBanner: String = "Initializing LiDAR..."
    @Published private(set) var lastSpokenCue: String = "Sonar Only · Swipe down from top to label an object."

    private let session = ARSession()
    private let processor = LiDARSessionProcessor()

    private let audioEngine = SpatialAudioEngine()
    private let hapticEngine = HapticFeedbackEngine()
    private let voiceGuide = VoiceGuide()

    private var mapJSONURL: URL {
        FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
            .appendingPathComponent("clearpath_map.json")
    }

    private var worldMapURL: URL {
        FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
            .appendingPathComponent("clearpath_worldmap.bin")
    }

    init() {
        let hasSmoothed = ARWorldTrackingConfiguration.supportsFrameSemantics(.smoothedSceneDepth)
        let hasDepth = ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth)
        self.hardwareSupported = hasSmoothed || hasDepth

        session.delegate = processor
        session.delegateQueue = processor.queue

        processor.onSnapshot = { [weak self] newSnapshot in
            Task { @MainActor [weak self] in
                self?.handleSnapshot(newSnapshot)
            }
        }
        processor.onMapSnapshot = { [weak self] newMap in
            Task { @MainActor [weak self] in
                self?.mapSnapshot = newMap
            }
        }
        processor.onInterruptionChanged = { [weak self] interrupted in
            Task { @MainActor [weak self] in
                guard let self else { return }
                if interrupted {
                    self.statusBanner = "Camera interrupted — waiting to resume..."
                } else if self.isRunning && !self.isPaused {
                    self.start()
                }
            }
        }

        audioEngine.onRouteChanged = { [weak self] headphones in
            Task { @MainActor [weak self] in
                self?.isHeadphonesConnected = headphones
            }
        }
        voiceGuide.onSpoken = { [weak self] text in
            self?.lastSpokenCue = text
        }
        isHeadphonesConnected = audioEngine.isHeadphonesConnected
    }

    func start(initialWorldMap: ARWorldMap? = nil) {
        guard hardwareSupported else {
            statusBanner = "LiDAR scanner required (iPhone 12 Pro or newer)."
            return
        }

        let config = ARWorldTrackingConfiguration()
        config.worldAlignment = .gravity
        config.planeDetection = [.horizontal]

        if ARWorldTrackingConfiguration.supportsFrameSemantics(.smoothedSceneDepth) {
            config.frameSemantics.insert(.smoothedSceneDepth)
        } else if ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
            config.frameSemantics.insert(.sceneDepth)
        }

        if ARWorldTrackingConfiguration.supportsSceneReconstruction(.meshWithClassification) {
            config.sceneReconstruction = .meshWithClassification
        }

        if let worldMap = initialWorldMap {
            config.initialWorldMap = worldMap
        }

        session.run(config, options: initialWorldMap == nil ? [.resetTracking, .removeExistingAnchors] : [.resetTracking])
        if feedbackMode.sonarEnabled {
            audioEngine.start()
        }
        hapticEngine.prepareEngine()

        isRunning = true
        isPaused = false
        statusBanner = initialWorldMap == nil ? "Scanning & mapping..." : "Relocalizing saved map..."
        UIApplication.shared.isIdleTimerDisabled = true
    }

    func stop() {
        session.pause()
        audioEngine.stop()
        hapticEngine.stop()
        voiceGuide.stopSpeaking()
        isRunning = false
        UIApplication.shared.isIdleTimerDisabled = false
    }

    func togglePause() {
        guard hardwareSupported else { return }
        if isPaused {
            isPaused = false
            if feedbackMode.sonarEnabled { audioEngine.start() }
            hapticEngine.prepareEngine()
            hapticEngine.playPauseToggle(paused: false)
            voiceGuide.speakImmediately("Scanning resumed.")
            statusBanner = "Scanning"
            UIApplication.shared.isIdleTimerDisabled = true
        } else {
            isPaused = true
            audioEngine.stop()
            voiceGuide.stopSpeaking()
            hapticEngine.playPauseToggle(paused: true)
            voiceGuide.speakImmediately("Paused.")
            statusBanner = "Paused — double tap to resume"
            UIApplication.shared.isIdleTimerDisabled = false
        }
    }

    func describeSceneOnDemand() {
        hapticEngine.playGestureConfirm()
        let summary = CueFormatter.describeScene(snapshot)
        voiceGuide.speakImmediately(summary)
        if feedbackMode.sonarEnabled, let openAz = snapshot.clearestHeadingAzimuthRadians {
            audioEngine.playOpenPathBeacon(azimuthRadians: openAz)
        }
    }

    func cycleFeedbackMode(forward: Bool = true) {
        feedbackMode = forward ? feedbackMode.next() : feedbackMode.previous()
        hapticEngine.playGestureConfirm()
        if !feedbackMode.sonarEnabled {
            audioEngine.stop()
        } else if !isPaused {
            audioEngine.start()
        }
        voiceGuide.speakImmediately("Mode: \(feedbackMode.displayName).")
    }

    func recalibrateFloor() {
        hapticEngine.playGestureConfirm()
        processor.resetFloorCalibration()
        voiceGuide.speakImmediately("Floor recalibrated.")
    }

    func clearEnvironmentMap() {
        hapticEngine.playGestureConfirm()
        processor.clearMap()
        voiceGuide.speakImmediately("Map cleared.")
    }

    func saveEnvironmentMap() {
        hapticEngine.playGestureConfirm()
        if let jsonData = processor.exportMapJSON() {
            try? jsonData.write(to: mapJSONURL, options: .atomic)
        }
        session.getCurrentWorldMap { [weak self] worldMap, _ in
            guard let self else { return }
            if let worldMap,
               let archived = try? NSKeyedArchiver.archivedData(withRootObject: worldMap, requiringSecureCoding: true) {
                try? archived.write(to: self.worldMapURL, options: .atomic)
            }
            Task { @MainActor [weak self] in
                self?.voiceGuide.speakImmediately("Map saved.")
                self?.statusBanner = "Map saved to device."
            }
        }
    }

    func loadSavedEnvironmentMap() {
        hapticEngine.playGestureConfirm()
        var loadedAnything = false
        if let jsonData = try? Data(contentsOf: mapJSONURL) {
            loadedAnything = processor.importMapJSON(jsonData)
        }
        if let worldData = try? Data(contentsOf: worldMapURL),
           let worldMap = try? NSKeyedUnarchiver.unarchivedObject(ofClass: ARWorldMap.self, from: worldData) {
            start(initialWorldMap: worldMap)
            voiceGuide.speakImmediately("Saved map loaded. Look around slowly to relocalize.")
        } else if loadedAnything {
            voiceGuide.speakImmediately("Saved labels loaded.")
        } else {
            voiceGuide.speakImmediately("No saved map found yet.")
        }
    }

    /// Snapshots the object currently straight ahead so the user can correct/teach it via text.
    func beginObjectCorrection() {
        hapticEngine.playGestureConfirm()
        audioEngine.silenceContinuousTones()
        let center = snapshot.sectors[Sector.center.rawValue]
        let worldPt = center.representativeWorldPoint ?? processor.fallbackPointAhead(distance: min(center.distanceMeters, 1.5))
        let featurePrint = processor.latestCenterFeaturePrint()
        let suggestedName = (center.label == "clear" || center.label == "object") ? "" : center.label
        let suggestedHardness: SurfaceHardness = (center.hardness == .unknown) ? .hard : center.hardness

        pendingCorrection = PendingObjectCorrection(
            worldPoint: worldPt,
            distanceMeters: center.distanceMeters,
            currentDescription: center.proximity == .clear
                ? "Nothing close straight ahead"
                : "\(center.qualitativeDescription) at \(CueFormatter.formattedMeters(center.distanceMeters))",
            initialName: suggestedName,
            initialHardness: suggestedHardness,
            featurePrint: featurePrint
        )
    }

    func submitObjectCorrection(
        pending: PendingObjectCorrection,
        name: String,
        materialDescriptor: String?,
        hardness: SurfaceHardness
    ) {
        let trimmed = name.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmed.isEmpty else {
            pendingCorrection = nil
            return
        }

        processor.commitUserCorrection(
            at: pending.worldPoint,
            floorLevel: snapshot.floorLevel,
            name: trimmed,
            materialDescriptor: materialDescriptor,
            hardness: hardness,
            featurePrint: pending.featurePrint
        )
        pendingCorrection = nil
        audioEngine.playSampleTone(hardness: hardness, azimuthRadians: 0)
        voiceGuide.speakImmediately("Learned \(trimmed), \(hardness.displayName.lowercased()).")
    }

    func previewTone(hardness: SurfaceHardness, azimuthRadians: Float = 0) {
        audioEngine.playSampleTone(hardness: hardness, azimuthRadians: azimuthRadians)
    }

    private func handleSnapshot(_ newSnapshot: SpatialSnapshot) {
        self.snapshot = newSnapshot

        guard isRunning, !isPaused, pendingCorrection == nil else {
            audioEngine.silenceContinuousTones()
            return
        }

        if !newSnapshot.trackingGood {
            statusBanner = "Warming up tracking — move phone gently."
        } else if newSnapshot.stairsState == .stairsDownAhead {
            statusBanner = "STAIRS DOWN AHEAD"
        } else if newSnapshot.stairsState == .stairsUpAhead {
            statusBanner = "STAIRS UP AHEAD"
        } else if newSnapshot.dropOff == .confirmed {
            statusBanner = "WARNING: Drop-off detected ahead!"
        } else if newSnapshot.tiltStatus == .tooHigh {
            statusBanner = "Aim slightly lower (~15° down)"
        } else if newSnapshot.tiltStatus == .tooLow {
            statusBanner = "Aim slightly higher"
        } else {
            let routeText = isHeadphonesConnected ? "3D Headphones" : "Stereo Speaker"
            statusBanner = "\(feedbackMode.displayName) · \(routeText)"
        }

        audioEngine.process(snapshot: newSnapshot, enabled: feedbackMode.sonarEnabled)
        hapticEngine.process(snapshot: newSnapshot, enabled: feedbackMode.hapticsEnabled)
        voiceGuide.process(snapshot: newSnapshot, enabled: feedbackMode.voiceEnabled)
    }
}
