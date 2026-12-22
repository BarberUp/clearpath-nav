import AVFoundation
import ClearPathCore
import Foundation
import QuartzCore

/// 3D spatialized audio sonar and directional open-path chimes using AVAudioEnvironmentNode.
/// Uses synthesized mono PCM buffers so HRTF spatialization works out of the box with headphones/AirPods
/// and falls back cleanly to stereo panning on the iPhone speakers.
final class SpatialAudioEngine: NSObject {
    private let engine = AVAudioEngine()
    private let environment = AVAudioEnvironmentNode()
    private let sonarPlayer = AVAudioPlayerNode()
    private let chimePlayer = AVAudioPlayerNode()

    private let sampleRate: Double = 44_100
    private var noticeBuffer: AVAudioPCMBuffer?
    private var cautionBuffer: AVAudioPCMBuffer?
    private var stopBuffer: AVAudioPCMBuffer?
    private var dropOffBuffer: AVAudioPCMBuffer?
    private var openPathBuffer: AVAudioPCMBuffer?

    private var isStarted = false
    private var lastSonarTime: TimeInterval = 0
    private var lastDropOffTime: TimeInterval = 0

    var onRouteChanged: ((Bool) -> Void)?

    override init() {
        super.init()
        setupBuffers()
        setupGraph()
        observeAudioNotifications()
    }

    deinit {
        NotificationCenter.default.removeObserver(self)
        stop()
    }

    var isHeadphonesConnected: Bool {
        let outputs = AVAudioSession.sharedInstance().currentRoute.outputs
        return outputs.contains { output in
            switch output.portType {
            case .headphones, .bluetoothA2DP, .bluetoothHFP, .bluetoothLE, .usbAudio:
                return true
            default:
                return false
            }
        }
    }

    func start() {
        configureAudioSession()
        updateSpatialRenderingMode()

        guard !engine.isRunning else {
            isStarted = true
            return
        }
        do {
            try engine.start()
            if !sonarPlayer.isPlaying { sonarPlayer.play() }
            if !chimePlayer.isPlaying { chimePlayer.play() }
            isStarted = true
        } catch {
            isStarted = false
        }
    }

    func stop() {
        sonarPlayer.stop()
        chimePlayer.stop()
        if engine.isRunning {
            engine.stop()
        }
        isStarted = false
    }

    /// Drives continuous distance-paced 3D sonar pings and drop-off chimes from live snapshots.
    func process(snapshot: SpatialSnapshot, enabled: Bool) {
        guard enabled, snapshot.trackingGood else { return }
        if !isStarted || !engine.isRunning {
            start()
        }

        let now = CACurrentMediaTime()

        // High-priority descending chime for confirmed drop-offs.
        if snapshot.dropOff == .confirmed {
            if now - lastDropOffTime >= 0.70 {
                lastDropOffTime = now
                playDropOffChime()
            }
            return
        }

        // Silent when the forward corridor is completely clear (> notice threshold).
        guard snapshot.nearestProximity != .clear else { return }

        let interval = sonarInterval(for: snapshot.nearestDistanceMeters, level: snapshot.nearestProximity)
        guard now - lastSonarTime >= interval else { return }
        lastSonarTime = now

        let buffer: AVAudioPCMBuffer?
        switch snapshot.nearestProximity {
        case .clear:
            buffer = nil
        case .notice:
            buffer = noticeBuffer
        case .caution:
            buffer = cautionBuffer
        case .stop:
            buffer = stopBuffer
        }

        guard let pingBuffer = buffer else { return }

        let dist = max(0.35, min(snapshot.nearestDistanceMeters, 3.0))
        let az = snapshot.nearestAzimuthRadians
        // AVAudioEnvironmentNode: listener faces -Z, +X is right, +Y is up.
        sonarPlayer.position = AVAudio3DPoint(
            x: sin(az) * dist,
            y: 0.0,
            z: -cos(az) * dist
        )
        sonarPlayer.scheduleBuffer(pingBuffer, at: nil, options: [], completionHandler: nil)
    }

    /// Plays a gentle upward chord spatialized toward the clearest open walking direction.
    func playOpenPathBeacon(azimuthRadians: Float) {
        if !isStarted || !engine.isRunning {
            start()
        }
        guard let buffer = openPathBuffer else { return }
        let dist: Float = 1.4
        chimePlayer.position = AVAudio3DPoint(
            x: sin(azimuthRadians) * dist,
            y: 0.15,
            z: -cos(azimuthRadians) * dist
        )
        chimePlayer.scheduleBuffer(buffer, at: nil, options: [.interrupts], completionHandler: nil)
    }

    private func playDropOffChime() {
        guard let buffer = dropOffBuffer else { return }
        chimePlayer.position = AVAudio3DPoint(x: 0, y: -0.6, z: -0.9)
        chimePlayer.scheduleBuffer(buffer, at: nil, options: [.interrupts], completionHandler: nil)
    }

    private func sonarInterval(for distanceMeters: Float, level: ProximityLevel) -> TimeInterval {
        switch level {
        case .clear:
            return 2.0
        case .notice:
            // 2.3m -> 0.85s, 1.35m -> 0.50s
            let t = max(0, min(1, Double((distanceMeters - 1.35) / 0.95)))
            return 0.50 + t * 0.35
        case .caution:
            // 1.35m -> 0.44s, 0.75m -> 0.24s
            let t = max(0, min(1, Double((distanceMeters - 0.75) / 0.60)))
            return 0.24 + t * 0.20
        case .stop:
            // < 0.75m -> rapid 0.13s..0.20s
            let t = max(0, min(1, Double((distanceMeters - 0.25) / 0.50)))
            return 0.13 + t * 0.07
        }
    }

    private func configureAudioSession() {
        let session = AVAudioSession.sharedInstance()
        do {
            try session.setCategory(.playback, mode: .default, options: [.mixWithOthers])
            try session.setActive(true)
        } catch {
            // Non-fatal; playback will retry on next frame.
        }
    }

    private func setupGraph() {
        let monoFormat = AVAudioFormat(standardFormatWithSampleRate: sampleRate, channels: 1)!

        engine.attach(environment)
        engine.attach(sonarPlayer)
        engine.attach(chimePlayer)

        environment.listenerPosition = AVAudio3DPoint(x: 0, y: 0, z: 0)
        environment.listenerAngularOrientation = AVAudio3DAngularOrientation(yaw: 0, pitch: 0, roll: 0)
        environment.distanceAttenuationParameters.distanceAttenuationModel = .inverse
        environment.distanceAttenuationParameters.referenceDistance = 0.65
        environment.distanceAttenuationParameters.maximumDistance = 4.0
        environment.distanceAttenuationParameters.rolloffFactor = 1.15

        engine.connect(sonarPlayer, to: environment, format: monoFormat)
        engine.connect(chimePlayer, to: environment, format: monoFormat)
        engine.connect(environment, to: engine.mainMixerNode, format: nil)

        engine.mainMixerNode.outputVolume = 0.9
    }

    private func updateSpatialRenderingMode() {
        let headphones = isHeadphonesConnected
        let algo: AVAudio3DMixingRenderingAlgorithm = headphones ? .HRTFHQ : .equalPowerPanning
        sonarPlayer.renderingAlgorithm = algo
        chimePlayer.renderingAlgorithm = algo
        onRouteChanged?(headphones)
    }

    private func observeAudioNotifications() {
        NotificationCenter.default.addObserver(
            self,
            selector: #selector(handleRouteChange),
            name: AVAudioSession.routeChangeNotification,
            object: nil
        )
        NotificationCenter.default.addObserver(
            self,
            selector: #selector(handleInterruption),
            name: AVAudioSession.interruptionNotification,
            object: nil
        )
    }

    @objc private func handleRouteChange() {
        updateSpatialRenderingMode()
        if isStarted && !engine.isRunning {
            start()
        }
    }

    @objc private func handleInterruption(_ notification: Notification) {
        guard let info = notification.userInfo,
              let typeValue = info[AVAudioSessionInterruptionTypeKey] as? UInt,
              let type = AVAudioSession.InterruptionType(rawValue: typeValue) else {
            return
        }
        if type == .ended {
            start()
        }
    }

    private func setupBuffers() {
        noticeBuffer = makeToneBuffer(frequency: 440, secondHarmonic: 0.20, duration: 0.075, gain: 0.26)
        cautionBuffer = makeToneBuffer(frequency: 659.25, secondHarmonic: 0.25, duration: 0.065, gain: 0.34)
        stopBuffer = makeToneBuffer(frequency: 932.33, secondHarmonic: 0.30, duration: 0.055, gain: 0.44)
        dropOffBuffer = makeTwoToneBuffer(freq1: 880, freq2: 440, toneDuration: 0.095, gain: 0.46)
        openPathBuffer = makeTwoToneBuffer(freq1: 523.25, freq2: 783.99, toneDuration: 0.075, gain: 0.30)
    }

    /// Synthesizes a warm, percussive marimba-like ping with fast attack and exponential decay.
    private func makeToneBuffer(
        frequency: Double,
        secondHarmonic: Double,
        duration: Double,
        gain: Float
    ) -> AVAudioPCMBuffer? {
        guard let format = AVAudioFormat(standardFormatWithSampleRate: sampleRate, channels: 1) else {
            return nil
        }
        let frameCount = AVAudioFrameCount(sampleRate * duration)
        guard let buffer = AVAudioPCMBuffer(pcmFormat: format, frameCapacity: frameCount),
              let channel = buffer.floatChannelData?[0] else {
            return nil
        }
        buffer.frameLength = frameCount

        let attackSamples = max(1.0, sampleRate * 0.004)
        for i in 0 ..< Int(frameCount) {
            let t = Double(i) / sampleRate
            let attack = min(1.0, Double(i) / attackSamples)
            let decay = exp(-t / (duration * 0.32))
            let env = Float(attack * decay) * gain

            let wave = sin(2.0 * .pi * frequency * t)
                + secondHarmonic * sin(2.0 * .pi * frequency * 2.0 * t)
            channel[i] = Float(wave) * env
        }
        return buffer
    }

    /// Synthesizes a crisp two-note interval (descending for drop-off, ascending for open path).
    private func makeTwoToneBuffer(
        freq1: Double,
        freq2: Double,
        toneDuration: Double,
        gain: Float
    ) -> AVAudioPCMBuffer? {
        guard let format = AVAudioFormat(standardFormatWithSampleRate: sampleRate, channels: 1) else {
            return nil
        }
        let totalDuration = toneDuration * 2.0
        let frameCount = AVAudioFrameCount(sampleRate * totalDuration)
        guard let buffer = AVAudioPCMBuffer(pcmFormat: format, frameCapacity: frameCount),
              let channel = buffer.floatChannelData?[0] else {
            return nil
        }
        buffer.frameLength = frameCount

        let splitFrame = Int(sampleRate * toneDuration)
        let attackSamples = max(1.0, sampleRate * 0.004)

        for i in 0 ..< Int(frameCount) {
            let isSecond = i >= splitFrame
            let localIndex = isSecond ? (i - splitFrame) : i
            let localT = Double(localIndex) / sampleRate
            let freq = isSecond ? freq2 : freq1

            let attack = min(1.0, Double(localIndex) / attackSamples)
            let decay = exp(-localT / (toneDuration * 0.42))
            let env = Float(attack * decay) * gain

            let wave = sin(2.0 * .pi * freq * localT) + 0.18 * sin(2.0 * .pi * freq * 2.0 * localT)
            channel[i] = Float(wave) * env
        }
        return buffer
    }
}
