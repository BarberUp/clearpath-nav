import ARKit
import ClearPathCore
import Combine
import CoreImage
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
/// Fuses LiDAR depth, ARKit mesh labels, Apple Vision recognition, live 2D EnvironmentMapStore,
/// and zero-retention portrait JPEG capture for on-demand Gemini Vision calls.
private final class LiDARSessionProcessor: NSObject, ARSessionDelegate {
    let queue = DispatchQueue(label: "com.clearpath.lidar.processing", qos: .userInteractive)

    private let analyzer = CorridorAnalyzer()
    private let meshTracker = MeshClassifierTracker()
    private let visionRecognizer = VisionObjectRecognizer()
    private let mapStore = EnvironmentMapStore()
    private let ciContext = CIContext(options: [.useSoftwareRenderer: false])

    private var lastFrameTimestamp: TimeInterval = 0
    private var lastMapPublishTimestamp: TimeInterval = 0
    private var latestCameraY: Float = 1.18
    private var latestBasis: CameraHeadingBasis?
    private var streamLiveMeshChunks: Bool = false

    private struct PendingCapture {
        let maxDimension: CGFloat
        let completion: (Data?) -> Void
    }
    private var pendingCapture: PendingCapture?

    var onSnapshot: ((SpatialSnapshot) -> Void)?
    var onMapSnapshot: ((MapRenderSnapshot) -> Void)?
    var onMeshDelta: (([LiDARMeshChunk], [UUID]) -> Void)?
    var onLiveCameraTransform: ((simd_float4x4) -> Void)?
    var onInterruptionChanged: ((Bool) -> Void)?

    func setLiveMeshStreaming(_ enabled: Bool) {
        queue.async { [weak self] in
            self?.streamLiveMeshChunks = enabled
        }
    }

    func addPin(name: String, at position: SIMD3<Float>, floor: Int) -> SavedPin {
        let pin = mapStore.addPin(name: name, at: position, floor: floor)
        onMapSnapshot?(mapStore.renderSnapshot())
        return pin
    }

    func removePin(id: UUID) {
        mapStore.removePin(id: id)
        onMapSnapshot?(mapStore.renderSnapshot())
    }

    func allPins() -> [SavedPin] {
        mapStore.allPins()
    }

    func walkedGraph() -> [WalkedNode] {
        mapStore.walkedGraph()
    }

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

    /// Captures the next incoming ARFrame as an upright portrait JPEG without retaining the ARFrame.
    func captureNextPortraitJPEG(maxDimension: CGFloat, completion: @escaping (Data?) -> Void) {
        queue.async { [weak self] in
            guard let self else {
                completion(nil)
                return
            }
            if let existing = self.pendingCapture {
                existing.completion(nil)
            }
            self.pendingCapture = PendingCapture(maxDimension: maxDimension, completion: completion)
        }
    }

    func applyGeminiLabel(at worldPoint: SIMD3<Float>, floorLevel: Int, label: String, hardness: SurfaceHardness) {
        queue.async { [weak self] in
            guard let self else { return }
            let identity = ObjectIdentity(name: label, materialDescriptor: nil, hardness: hardness, isUserCorrected: false)
            self.mapStore.upsertAutoObject(at: worldPoint, floorLevel: floorLevel, identity: identity)
            self.onMapSnapshot?(self.mapStore.renderSnapshot())
        }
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
        if streamLiveMeshChunks {
            let removedMeshIDs = anchors.compactMap { ($0 as? ARMeshAnchor)?.identifier }
            if !removedMeshIDs.isEmpty {
                onMeshDelta?([], removedMeshIDs)
            }
        }
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        // Stream 60 FPS 6-DOF phone camera transform into Live 3D Phone POV before throttling depth math!
        if streamLiveMeshChunks {
            onLiveCameraTransform?(frame.camera.transform)
        }

        // Fulfill any pending Gemini snapshot request immediately (even before throttling).
        if let capture = pendingCapture {
            pendingCapture = nil
            let jpeg = renderPortraitJPEG(from: frame.capturedImage, maxDimension: capture.maxDimension)
            capture.completion(jpeg)
        }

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

        let detectedPeople = visionRecognizer.detectPeopleIfNeeded(
            capturedImage: frame.capturedImage,
            depthData: depthData,
            intrinsics: frame.camera.intrinsics,
            cameraTransform: frame.camera.transform,
            basis: basis,
            timestamp: timestamp
        )

        let visualHazards = visionRecognizer.detectVisualHazardsIfNeeded(
            capturedImage: frame.capturedImage,
            timestamp: timestamp
        )

        let (points, centerLowConfRatio) = extractWorldPoints(
            depthData: depthData,
            capturedImage: frame.capturedImage,
            intrinsics: frame.camera.intrinsics,
            cameraTransform: frame.camera.transform
        )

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
            visualHazards: visualHazards,
            centerLowConfidenceRatio: centerLowConfRatio,
            trackingGood: trackingGood
        )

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

        if trackingGood {
            let floorY = snapshot.estimatedFloorY ?? (basis.position.y - analyzer.config.defaultCameraHeightMeters)
            mapStore.ingestFrame(
                worldPoints: points,
                basis: basis,
                floorY: floorY,
                floorLevel: snapshot.floorLevel,
                isOnStairs: snapshot.stairsState != .none,
                detectedPeople: detectedPeople,
                hardnessForPoint: { [weak self] pt in
                    guard let self else { return .unknown }
                    let meshKind = self.meshTracker.lookupSurface(near: pt, maxRadiusMeters: 0.40)
                    return self.visionRecognizer.lookupIdentity(near: pt, meshKind: meshKind, timestamp: timestamp).hardness
                }
            )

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

    private func renderPortraitJPEG(from pixelBuffer: CVPixelBuffer, maxDimension: CGFloat) -> Data? {
        let oriented = CIImage(cvPixelBuffer: pixelBuffer).oriented(.right)
        let extent = oriented.extent
        let longest = max(extent.width, extent.height)
        let scale = longest > maxDimension ? (maxDimension / longest) : 1.0
        let scaled = scale < 1.0
            ? oriented.transformed(by: CGAffineTransform(scaleX: scale, y: scale))
            : oriented
        guard let cgImage = ciContext.createCGImage(scaled, from: scaled.extent) else { return nil }
        return UIImage(cgImage: cgImage).jpegData(compressionQuality: 0.72)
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
            if streamLiveMeshChunks {
                let chunks = meshAnchors.compactMap { LiDARMeshChunk.extract(from: $0) }
                if !chunks.isEmpty {
                    onMeshDelta?(chunks, [])
                }
            }
        }
    }

    private func extractWorldPoints(
        depthData: ARDepthData,
        capturedImage: CVPixelBuffer,
        intrinsics: simd_float3x3,
        cameraTransform: simd_float4x4
    ) -> (points: [SIMD3<Float>], centerLowConfidenceRatio: Float) {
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

        guard let depthBase = CVPixelBufferGetBaseAddress(depthMap) else { return ([], 0) }
        let depthBytesPerRow = CVPixelBufferGetBytesPerRow(depthMap)

        let confBase = confidenceMap.flatMap { CVPixelBufferGetBaseAddress($0) }
        let confBytesPerRow = confidenceMap.map { CVPixelBufferGetBytesPerRow($0) } ?? 0

        let step = 3
        var worldPoints: [SIMD3<Float>] = []
        worldPoints.reserveCapacity((depthWidth / step + 1) * (depthHeight / step + 1))

        // Track low-confidence dropout ratio in the center 40% patch (signature of clear glass & mirrors).
        let centerUStart = depthWidth * 3 / 10
        let centerUEnd = depthWidth * 7 / 10
        let centerVStart = depthHeight * 3 / 10
        let centerVEnd = depthHeight * 7 / 10
        var centerTotal = 0
        var centerLowConf = 0

        for dv in stride(from: 0, to: depthHeight, by: step) {
            let depthRow = depthBase.advanced(by: dv * depthBytesPerRow).assumingMemoryBound(to: Float32.self)
            let confRow = confBase?.advanced(by: dv * confBytesPerRow).assumingMemoryBound(to: UInt8.self)

            for du in stride(from: 0, to: depthWidth, by: step) {
                let inCenter = (du >= centerUStart && du <= centerUEnd && dv >= centerVStart && dv <= centerVEnd)
                if inCenter { centerTotal += 1 }

                if let cRow = confRow, Int(cRow[du]) == ARConfidenceLevel.low.rawValue {
                    if inCenter { centerLowConf += 1 }
                    continue
                }
                let depth = depthRow[du]
                guard depth.isFinite, depth >= 0.25, depth <= 4.5 else {
                    if inCenter && !depth.isFinite { centerLowConf += 1 }
                    continue
                }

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

        let ratio: Float = centerTotal > 0 ? Float(centerLowConf) / Float(centerTotal) : 0
        return (worldPoints, ratio)
    }
}

/// Orchestrates ARKit LiDAR capture, live 2D mapping, Gemini Vision descriptions, user teaching, and stereo audio.
@MainActor
final class NavigationCoordinator: ObservableObject {
    @Published private(set) var snapshot: SpatialSnapshot = .empty
    @Published private(set) var mapSnapshot: MapRenderSnapshot = .empty
    @Published private(set) var isRunning: Bool = false
    @Published private(set) var isPaused: Bool = false
    @Published var feedbackMode: FeedbackMode = .sonarOnly
    @Published var isHeadingUpMap: Bool = true
    @Published var pendingCorrection: PendingObjectCorrection?
    @Published var isShowing3DMeshViewer: Bool = false
    @Published private(set) var savedPins: [SavedPin] = []
    @Published private(set) var activeNavigation: ActiveNavigationState?
    @Published var navigationAudioMode: NavigationAudioMode = .tonalBeacon
    @Published private(set) var isQueryingGemini: Bool = false
    @Published private(set) var geminiConfigured: Bool = false
    @Published private(set) var lastGeminiError: String = ""
    @Published private(set) var isHeadphonesConnected: Bool = false
    @Published private(set) var hardwareSupported: Bool = true
    @Published private(set) var statusBanner: String = "Initializing LiDAR..."
    @Published private(set) var lastSpokenCue: String = "Tap: Gemini object · Hold: Detailed movement scene."

    private let session = ARSession()
    private let processor = LiDARSessionProcessor()
    let live3DController = Live3DMeshController()

    private let audioEngine = SpatialAudioEngine()
    private let hapticEngine = HapticFeedbackEngine()
    private let voiceGuide = VoiceGuide()
    let geminiClient = GeminiVisionClient()

    private var isVoiceSpeaking = false
    private var geminiTask: Task<Void, Never>?
    private var destinationPin: SavedPin?
    private var lastNavPlanTime: TimeInterval = 0
    private var lastVerbalNavTime: TimeInterval = 0
    private var lastVerbalNavCue: String = ""
    private var lastRouteStairAlertTime: TimeInterval = 0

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
        self.geminiConfigured = geminiClient.hasAPIKey

        session.delegate = processor
        session.delegateQueue = processor.queue

        processor.onSnapshot = { [weak self] newSnapshot in
            Task { @MainActor [weak self] in
                self?.handleSnapshot(newSnapshot)
            }
        }
        processor.onMapSnapshot = { [weak self] newMap in
            Task { @MainActor [weak self] in
                guard let self else { return }
                self.mapSnapshot = newMap
                self.savedPins = self.processor.allPins()
                if self.isShowing3DMeshViewer {
                    self.live3DController.syncPins(self.savedPins)
                }
            }
        }
        processor.onMeshDelta = { [weak self] updated, removed in
            Task { @MainActor [weak self] in
                guard let self, self.isShowing3DMeshViewer else { return }
                self.live3DController.applyChunkUpdates(updated: updated, removed: removed)
            }
        }
        processor.onLiveCameraTransform = { [weak self] camTransform in
            Task { @MainActor [weak self] in
                guard let self, self.isShowing3DMeshViewer else { return }
                self.live3DController.updateLivePhoneCamera(camTransform)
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
        voiceGuide.onSpeakingStateChanged = { [weak self] speaking in
            guard let self else { return }
            self.isVoiceSpeaking = speaking
            if speaking {
                self.audioEngine.silenceObstacleTones()
            }
        }
        isHeadphonesConnected = audioEngine.isHeadphonesConnected
    }

    func refreshGeminiStatus() {
        geminiConfigured = geminiClient.hasAPIKey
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
        geminiTask?.cancel()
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
            geminiTask?.cancel()
            isQueryingGemini = false
            audioEngine.stop()
            voiceGuide.stopSpeaking()
            hapticEngine.playPauseToggle(paused: true)
            voiceGuide.speakImmediately("Paused.")
            statusBanner = "Paused — double tap to resume"
            UIApplication.shared.isIdleTimerDisabled = false
        }
    }

    /// Single Tap: Gemini-powered description of the central object (falls back to on-device if offline or no key).
    func describeCentralObjectWithGemini() {
        hapticEngine.playGestureConfirm()
        let currentSnap = snapshot

        guard geminiClient.hasAPIKey else {
            let fallback = CueFormatter.describeScene(currentSnap)
            voiceGuide.speakImmediately("Add a Gemini key in sparkle settings for AI descriptions. \(fallback)")
            if feedbackMode.sonarEnabled, let openAz = currentSnap.clearestHeadingAzimuthRadians {
                audioEngine.playOpenPathBeacon(azimuthRadians: openAz)
            }
            return
        }

        geminiTask?.cancel()
        isQueryingGemini = true
        lastSpokenCue = "Asking Gemini about center object..."

        geminiTask = Task { [weak self] in
            guard let self else { return }
            let jpeg = await self.capturePortraitJPEG(maxDimension: 768)
            guard !Task.isCancelled else { return }

            guard let jpeg else {
                self.isQueryingGemini = false
                self.voiceGuide.speakImmediately(CueFormatter.describeScene(currentSnap))
                return
            }

            do {
                let result = try await self.geminiClient.describeCentralObject(jpegData: jpeg, snapshot: currentSnap)
                guard !Task.isCancelled else { return }
                self.isQueryingGemini = false
                self.lastGeminiError = ""
                self.voiceGuide.speakImmediately(result.spokenDescription)

                // Automatically enrich the live 2D map & hard/soft stereo tone with Gemini's identification!
                let center = currentSnap.sectors[Sector.center.rawValue]
                if let label = result.shortLabel,
                   let worldPt = center.representativeWorldPoint,
                   center.distanceMeters <= 3.6 {
                    let hardness = result.hardness ?? VisionObjectRecognizer.inferHardness(fromUserText: label)
                    self.processor.applyGeminiLabel(
                        at: worldPt,
                        floorLevel: currentSnap.floorLevel,
                        label: label,
                        hardness: hardness
                    )
                }
            } catch {
                guard !Task.isCancelled else { return }
                self.isQueryingGemini = false
                let errText = error.localizedDescription
                self.lastGeminiError = errText
                let fallback = CueFormatter.describeScene(currentSnap)
                self.voiceGuide.speakImmediately("Gemini error. \(fallback)")
                self.lastSpokenCue = "Gemini error: \(errText)"
            }
        }
    }

    /// Long Press: Gemini-powered detailed movement-focused scene description (hallways, doors, obstacles, smaller objects).
    func describeDetailedSceneWithGemini() {
        hapticEngine.playPauseToggle(paused: false)
        let currentSnap = snapshot

        guard geminiClient.hasAPIKey else {
            let fallback = CueFormatter.describeScene(currentSnap)
            voiceGuide.speakImmediately("Add a Gemini key in sparkle settings for detailed scene guidance. \(fallback)")
            return
        }

        geminiTask?.cancel()
        isQueryingGemini = true
        lastSpokenCue = "Asking Gemini for detailed movement layout..."

        geminiTask = Task { [weak self] in
            guard let self else { return }
            let jpeg = await self.capturePortraitJPEG(maxDimension: 1024)
            guard !Task.isCancelled else { return }

            guard let jpeg else {
                self.isQueryingGemini = false
                self.voiceGuide.speakImmediately(CueFormatter.describeScene(currentSnap))
                return
            }

            do {
                let description = try await self.geminiClient.describeSceneForMovement(jpegData: jpeg, snapshot: currentSnap)
                guard !Task.isCancelled else { return }
                self.isQueryingGemini = false
                self.lastGeminiError = ""
                self.voiceGuide.speakImmediately(description, rate: 0.52)
            } catch {
                guard !Task.isCancelled else { return }
                self.isQueryingGemini = false
                let errText = error.localizedDescription
                self.lastGeminiError = errText
                let fallback = CueFormatter.describeScene(currentSnap)
                self.voiceGuide.speakImmediately("Gemini error. \(fallback)")
                self.lastSpokenCue = "Gemini error: \(errText)"
            }
        }
    }

    private func capturePortraitJPEG(maxDimension: CGFloat) async -> Data? {
        await withCheckedContinuation { continuation in
            processor.captureNextPortraitJPEG(maxDimension: maxDimension) { data in
                continuation.resume(returning: data)
            }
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

    func openLiDARMeshViewer() {
        hapticEngine.playGestureConfirm()
        audioEngine.silenceContinuousTones()

        let anchors = session.currentFrame?.anchors.compactMap { $0 as? ARMeshAnchor } ?? []
        let chunks = anchors.compactMap { LiDARMeshChunk.extract(from: $0) }
        let camTransform = session.currentFrame?.camera.transform ?? matrix_identity_float4x4

        live3DController.isLiveUpdating = true
        live3DController.seedInitialChunks(chunks, arkitCameraTransform: camTransform, pins: savedPins)
        processor.setLiveMeshStreaming(true)
        isShowing3DMeshViewer = true
    }

    func closeLiDARMeshViewer() {
        processor.setLiveMeshStreaming(false)
        isShowing3DMeshViewer = false
    }

    // MARK: - Pin Drop & Audio Navigation

    func dropPinHere(name: String) {
        hapticEngine.playGestureConfirm()
        let floorY = snapshot.estimatedFloorY ?? 0.0
        let pos = SIMD3<Float>(snapshot.userPositionXZ.x, floorY, snapshot.userPositionXZ.y)
        let pin = processor.addPin(name: name, at: pos, floor: snapshot.floorLevel)
        savedPins = processor.allPins()
        voiceGuide.speakImmediately("Dropped pin \(pin.name).")
    }

    func deletePin(id: UUID) {
        if destinationPin?.id == id {
            stopNavigation()
        }
        processor.removePin(id: id)
        savedPins = processor.allPins()
    }

    func startNavigation(to pin: SavedPin) {
        hapticEngine.playGestureConfirm()
        destinationPin = pin
        lastNavPlanTime = 0
        lastVerbalNavTime = 0
        lastVerbalNavCue = ""

        let userPos3D = SIMD3<Float>(
            snapshot.userPositionXZ.x,
            snapshot.estimatedFloorY ?? 0.0,
            snapshot.userPositionXZ.y
        )
        let state = IndoorPathfinder.planWalkedRoute(
            from: userPos3D,
            userForwardXZ: snapshot.userForwardXZ,
            userRightXZ: snapshot.userRightXZ,
            to: pin,
            walkedNodes: processor.walkedGraph(),
            liveSnapshot: snapshot
        )
        activeNavigation = state
        audioEngine.start()
        voiceGuide.speakImmediately("Navigating to \(pin.name), \(navigationAudioMode.displayName).")
    }

    func stopNavigation() {
        destinationPin = nil
        activeNavigation = nil
        audioEngine.updateNavigationBeacon(state: nil, environmentHardness: .unknown, enabled: false)
        hapticEngine.playGestureConfirm()
        voiceGuide.speakImmediately("Navigation stopped.")
    }

    func toggleNavigationAudioMode() {
        navigationAudioMode = navigationAudioMode.toggled()
        hapticEngine.playGestureConfirm()
        lastVerbalNavTime = 0
        if navigationAudioMode == .tonalBeacon {
            audioEngine.start()
        } else {
            audioEngine.updateNavigationBeacon(state: nil, environmentHardness: .unknown, enabled: false)
        }
        voiceGuide.speakImmediately("Navigation mode: \(navigationAudioMode.displayName).")
    }

    func previewTone(hardness: SurfaceHardness, azimuthRadians: Float = 0) {
        audioEngine.playSampleTone(hardness: hardness, azimuthRadians: azimuthRadians)
    }

    private func handleSnapshot(_ newSnapshot: SpatialSnapshot) {
        self.snapshot = newSnapshot

        guard isRunning, !isPaused, pendingCorrection == nil, !isShowing3DMeshViewer else {
            audioEngine.silenceContinuousTones()
            return
        }

        // Update live 3D walked-path navigation (~4 Hz re-plan, smooth 16 Hz heading every frame).
        if let dest = destinationPin, newSnapshot.trackingGood {
            let now = newSnapshot.timestamp
            let userPos3D = SIMD3<Float>(
                newSnapshot.userPositionXZ.x,
                newSnapshot.estimatedFloorY ?? 0.0,
                newSnapshot.userPositionXZ.y
            )
            if activeNavigation == nil || now - lastNavPlanTime >= 0.25 {
                lastNavPlanTime = now
                let updated = IndoorPathfinder.planWalkedRoute(
                    from: userPos3D,
                    userForwardXZ: newSnapshot.userForwardXZ,
                    userRightXZ: newSnapshot.userRightXZ,
                    to: dest,
                    walkedNodes: processor.walkedGraph(),
                    liveSnapshot: newSnapshot
                )
                activeNavigation = updated
                if updated.hasArrived {
                    destinationPin = nil
                    activeNavigation = nil
                    audioEngine.updateNavigationBeacon(state: nil, environmentHardness: .unknown, enabled: false)
                    audioEngine.playArrivalChime()
                    hapticEngine.playPauseToggle(paused: false)
                    voiceGuide.speakImmediately("You have arrived at \(dest.name).")
                }
            } else if let current = activeNavigation {
                let err = IndoorPathfinder.signedHeadingError(
                    from: newSnapshot.userPositionXZ,
                    to: current.nextWaypoint,
                    userForwardXZ: newSnapshot.userForwardXZ,
                    userRightXZ: newSnapshot.userRightXZ
                )
                let onHeading = abs(err) <= IndoorPathfinder.onHeadingToleranceRadians
                activeNavigation = ActiveNavigationState(
                    destination: current.destination,
                    waypoints: current.waypoints,
                    waypoints3D: current.waypoints3D,
                    remainingDistanceMeters: current.remainingDistanceMeters,
                    headingErrorRadians: err,
                    nextWaypoint: current.nextWaypoint,
                    isOnHeading: onHeading,
                    upcomingStairs: current.upcomingStairs,
                    verbalInstruction: current.verbalInstruction,
                    hasArrived: false
                )
            }
        }

        if !newSnapshot.trackingGood {
            statusBanner = "Warming up tracking — move phone gently."
        } else if isQueryingGemini {
            statusBanner = "Asking Gemini Vision..."
        } else if let nav = activeNavigation {
            statusBanner = "Nav -> \(nav.destination.name) (\(String(format: "%.1fm", nav.remainingDistanceMeters))) · \(navigationAudioMode.displayName)"
        } else if newSnapshot.stairsState == .stairsDownAhead {
            statusBanner = "STAIRS DOWN AHEAD"
        } else if newSnapshot.stairsState == .stairsUpAhead {
            statusBanner = "STAIRS UP AHEAD"
        } else if newSnapshot.stairsState == .stairsAhead {
            statusBanner = "STAIRS AHEAD"
        } else if newSnapshot.glassHazard == .mirror {
            statusBanner = "MIRROR AHEAD (LiDAR may see reflection)"
        } else if newSnapshot.glassHazard == .windowOrGlass {
            statusBanner = "GLASS / WINDOW AHEAD"
        } else if newSnapshot.dropOff == .confirmed {
            statusBanner = "WARNING: Drop-off detected ahead!"
        } else if newSnapshot.tiltStatus == .tooHigh {
            statusBanner = "Aim slightly lower (~15° down)"
        } else if newSnapshot.tiltStatus == .tooLow {
            statusBanner = "Aim slightly higher"
        } else {
            let routeText = isHeadphonesConnected ? "3D Headphones" : "Stereo Speaker"
            let aiBadge = geminiConfigured ? " · Gemini" : ""
            statusBanner = "\(feedbackMode.displayName) · \(routeText)\(aiBadge)"
        }

        // Always use live `voiceGuide.isCurrentlySpeaking` so audio can NEVER get stuck muted!
        let speakingNow = voiceGuide.isCurrentlySpeaking

        if let nav = activeNavigation {
            let center = newSnapshot.sectors[Sector.center.rawValue]
            if navigationAudioMode == .tonalBeacon {
                // Pure tonal navigation beacon: silent on heading, louder off heading in stereo ear,
                // while STILL preserving stair/drop-off/glass chimes and urgent close-wall warnings!
                audioEngine.silenceObstacleTones()
                audioEngine.playHazardChimesIfNeeded(snapshot: newSnapshot)
                audioEngine.updateNavigationBeacon(
                    state: nav,
                    environmentHardness: center.hardness,
                    enabled: !speakingNow
                )
                // Speak critical live safety hazards AND proactive walked-route upcoming stairs during tonal nav!
                if nav.upcomingStairs != .none && !speakingNow && (newSnapshot.timestamp - lastRouteStairAlertTime >= 3.4) {
                    lastRouteStairAlertTime = newSnapshot.timestamp
                    switch nav.upcomingStairs {
                    case .goingDown(let d):
                        voiceGuide.speakImmediately("Stairs going down in \(CueFormatter.formattedMeters(d)).")
                    case .goingUp(let d):
                        voiceGuide.speakImmediately("Stairs going up in \(CueFormatter.formattedMeters(d)).")
                    case .currentlyOnStairsDown:
                        voiceGuide.speakImmediately("Continue down the stairs.")
                    case .currentlyOnStairsUp:
                        voiceGuide.speakImmediately("Continue up the stairs.")
                    case .none:
                        break
                    }
                } else if newSnapshot.stairsState != .none
                    || newSnapshot.dropOff == .confirmed
                    || newSnapshot.stepUpDetected
                    || newSnapshot.glassHazard != .none
                    || center.proximity == .stop {
                    voiceGuide.process(snapshot: newSnapshot, enabled: true)
                }
            } else {
                // Verbal navigation: turn-by-turn + significant objects along the route (stairs, steps, walls, obstacles).
                audioEngine.updateNavigationBeacon(state: nil, environmentHardness: .unknown, enabled: false)
                let sonarActive = feedbackMode.sonarEnabled && !speakingNow
                audioEngine.process(snapshot: newSnapshot, enabled: sonarActive)

                let now = newSnapshot.timestamp
                let cueChanged = nav.verbalInstruction != lastVerbalNavCue
                let isUrgentHazard = newSnapshot.stairsState != .none
                    || newSnapshot.dropOff == .confirmed
                    || newSnapshot.stepUpDetected
                    || center.proximity == .stop
                let gap: TimeInterval = isUrgentHazard ? 1.8 : (cueChanged ? 2.4 : 4.2)

                if !speakingNow && (lastVerbalNavTime == 0 || now - lastVerbalNavTime >= gap) {
                    lastVerbalNavTime = now
                    lastVerbalNavCue = nav.verbalInstruction
                    voiceGuide.speakImmediately(nav.verbalInstruction)
                }
            }
            hapticEngine.process(snapshot: newSnapshot, enabled: feedbackMode.hapticsEnabled)
        } else {
            audioEngine.updateNavigationBeacon(state: nil, environmentHardness: .unknown, enabled: false)
            let sonarActive = feedbackMode.sonarEnabled && !speakingNow
            audioEngine.process(snapshot: newSnapshot, enabled: sonarActive)
            hapticEngine.process(snapshot: newSnapshot, enabled: feedbackMode.hapticsEnabled)
            voiceGuide.process(snapshot: newSnapshot, enabled: feedbackMode.voiceEnabled)
        }
    }
}
