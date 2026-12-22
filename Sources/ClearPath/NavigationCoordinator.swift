import ARKit
import ClearPathCore
import Combine
import Foundation
import UIKit

/// Background ARSessionDelegate that runs strictly on a dedicated serial queue.
/// Fuses LiDAR depth, ARKit mesh labels, and Apple Vision person + hard/soft classification.
private final class LiDARSessionProcessor: NSObject, ARSessionDelegate {
    let queue = DispatchQueue(label: "com.clearpath.lidar.processing", qos: .userInteractive)

    private let analyzer = CorridorAnalyzer()
    private let meshTracker = MeshClassifierTracker()
    private let visionRecognizer = VisionObjectRecognizer()
    private var lastFrameTimestamp: TimeInterval = 0
    private var latestCameraY: Float = 1.15

    var onSnapshot: ((SpatialSnapshot) -> Void)?
    var onInterruptionChanged: ((Bool) -> Void)?

    func resetFloorCalibration() {
        queue.async { [weak self] in
            self?.analyzer.resetFloorCalibration()
            self?.meshTracker.reset()
            self?.visionRecognizer.reset()
        }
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
        // Throttle depth processing to ~16 Hz to leave headroom for Vision Neural Engine inference.
        let timestamp = frame.timestamp
        guard timestamp - lastFrameTimestamp >= 0.060 else { return }
        lastFrameTimestamp = timestamp

        guard let depthData = frame.smoothedSceneDepth ?? frame.sceneDepth else { return }
        guard let basis = CorridorAnalyzer.cameraBasis(from: frame.camera.transform) else { return }

        latestCameraY = basis.position.y

        let trackingGood: Bool
        if case .normal = frame.camera.trackingState {
            trackingGood = true
        } else {
            trackingGood = false
        }

        // 1. Run Vision person recognition (~5.5 Hz) fused with LiDAR torso depth.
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

        // 3. Analyze corridor obstacles, drop-offs, open path, people, and hard/soft material tags.
        let snapshot = analyzer.analyze(
            worldPoints: points,
            basis: basis,
            timestamp: timestamp,
            surfaceLookup: { [weak self] pt in
                self?.meshTracker.lookupSurface(near: pt) ?? .unknown
            },
            hardnessLookup: { [weak self] pt, kind in
                self?.visionRecognizer.lookupHardness(near: pt, meshKind: kind, timestamp: timestamp)
                    ?? kind.defaultHardness
            },
            detectedPeople: detectedPeople,
            trackingGood: trackingGood
        )

        // 4. Periodically refine Hard vs. Soft classification (~3.3 Hz) on the closest active obstacle.
        visionRecognizer.classifyNearestObstacleIfNeeded(
            snapshot: snapshot,
            capturedImage: frame.capturedImage,
            intrinsics: frame.camera.intrinsics,
            cameraTransform: frame.camera.transform,
            timestamp: timestamp
        )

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
                let isLikelyFloor = (plane.classification == .floor) || (latestCameraY - planeY >= 0.65)
                if isLikelyFloor {
                    analyzer.updateFloorPlaneY(planeY)
                }
            }
        }
        if !meshAnchors.isEmpty {
            meshTracker.update(meshAnchors: meshAnchors)
        }
    }

    /// Unprojects subsampled LiDAR depth pixels into gravity-aligned world coordinates.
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

/// Orchestrates ARKit LiDAR capture, Vision recognition, and real-time stereo audio/haptic/voice output.
@MainActor
final class NavigationCoordinator: ObservableObject {
    @Published private(set) var snapshot: SpatialSnapshot = .empty
    @Published private(set) var isRunning: Bool = false
    @Published private(set) var isPaused: Bool = false
    @Published var feedbackMode: FeedbackMode = .sonarOnly
    @Published private(set) var isHeadphonesConnected: Bool = false
    @Published private(set) var hardwareSupported: Bool = true
    @Published private(set) var statusBanner: String = "Initializing LiDAR..."
    @Published private(set) var lastSpokenCue: String = "Sonar Only active · Tap anywhere for voice summary."

    private let session = ARSession()
    private let processor = LiDARSessionProcessor()

    private let audioEngine = SpatialAudioEngine()
    private let hapticEngine = HapticFeedbackEngine()
    private let voiceGuide = VoiceGuide()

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

    func start() {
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

        session.run(config, options: [.resetTracking, .removeExistingAnchors])
        audioEngine.start()
        hapticEngine.prepareEngine()

        isRunning = true
        isPaused = false
        statusBanner = "Scanning — hold phone at chest height, tilted slightly down."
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

    func previewTone(hardness: SurfaceHardness, azimuthRadians: Float = 0) {
        audioEngine.playSampleTone(hardness: hardness, azimuthRadians: azimuthRadians)
    }

    private func handleSnapshot(_ newSnapshot: SpatialSnapshot) {
        self.snapshot = newSnapshot

        guard isRunning, !isPaused else { return }

        if !newSnapshot.trackingGood {
            statusBanner = "Warming up tracking — move phone gently."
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
