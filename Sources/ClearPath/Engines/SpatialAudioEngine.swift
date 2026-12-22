import AVFoundation
import ClearPathCore
import Foundation
import QuartzCore

/// Multi-zone 3D spatial audio engine using AVAudioEnvironmentNode.
/// - Center (straight ahead): continuous sonar ping frequency smoothly reflects exact distance (~1 Hz at 2.6m -> ~10 Hz at 0.35m).
/// - Left & Right ears: quieter peripheral awareness pings for nearby side obstacles (< 1.45m).
/// - Material timbres: Hard (crisp woody knock), Soft (warm muffled low pulse), Person (friendly two-note chime).
final class SpatialAudioEngine: NSObject {
    private enum Zone: Int, CaseIterable {
        case left = 0
        case center = 1
        case right = 2
    }

    private let engine = AVAudioEngine()
    private let environment = AVAudioEnvironmentNode()
    private let leftPlayer = AVAudioPlayerNode()
    private let centerPlayer = AVAudioPlayerNode()
    private let rightPlayer = AVAudioPlayerNode()
    private let chimePlayer = AVAudioPlayerNode()

    private let sampleRate: Double = 44_100

    private var hardBuffers: [ProximityLevel: AVAudioPCMBuffer] = [:]
    private var softBuffers: [ProximityLevel: AVAudioPCMBuffer] = [:]
    private var personBuffers: [ProximityLevel: AVAudioPCMBuffer] = [:]
    private var neutralBuffers: [ProximityLevel: AVAudioPCMBuffer] = [:]

    private var dropOffBuffer: AVAudioPCMBuffer?
    private var openPathBuffer: AVAudioPCMBuffer?

    private var isStarted = false
    private var lastZonePingTime: [Zone: TimeInterval] = [.left: 0, .center: 0, .right: 0]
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
            for player in allPlayers where !player.isPlaying {
                player.play()
            }
            isStarted = true
        } catch {
            isStarted = false
        }
    }

    func stop() {
        for player in allPlayers {
            player.stop()
        }
        if engine.isRunning {
            engine.stop()
        }
        isStarted = false
    }

    /// Drives continuous straight-ahead distance-frequency sonar plus gentler stereo side pings.
    func process(snapshot: SpatialSnapshot, enabled: Bool) {
        guard enabled, snapshot.trackingGood else { return }
        if !isStarted || !engine.isRunning {
            start()
        }

        let now = CACurrentMediaTime()

        if snapshot.dropOff == .confirmed {
            if now - lastDropOffTime >= 0.90 {
                lastDropOffTime = now
                playDropOffChime()
            }
            return
        }

        // 1. CENTER (primary distance gauge): smooth continuous ping frequency straight ahead up to 2.6m.
        let centerReading = snapshot.sectors[Sector.center.rawValue]
        scheduleCenterZone(reading: centerReading, now: now)

        // 2. LEFT & RIGHT (quieter peripheral stereo awareness): only ping when within 1.45m or when a person is nearby.
        let leftReading = closer(snapshot.sectors[Sector.farLeft.rawValue], snapshot.sectors[Sector.left.rawValue])
        let rightReading = closer(snapshot.sectors[Sector.right.rawValue], snapshot.sectors[Sector.farRight.rawValue])

        scheduleSideZone(.left, reading: leftReading, player: leftPlayer, now: now)
        scheduleSideZone(.right, reading: rightReading, player: rightPlayer, now: now)
    }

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

    func playSampleTone(hardness: SurfaceHardness, azimuthRadians: Float = 0.0) {
        if !isStarted || !engine.isRunning {
            start()
        }
        guard let buffer = bufferFor(hardness: hardness, proximity: .caution) else { return }
        let dist: Float = 1.1
        chimePlayer.position = AVAudio3DPoint(
            x: sin(azimuthRadians) * dist,
            y: 0.0,
            z: -cos(azimuthRadians) * dist
        )
        chimePlayer.scheduleBuffer(buffer, at: nil, options: [.interrupts], completionHandler: nil)
    }

    private var allPlayers: [AVAudioPlayerNode] {
        [leftPlayer, centerPlayer, rightPlayer, chimePlayer]
    }

    private func closer(_ a: SectorReading, _ b: SectorReading) -> SectorReading {
        a.distanceMeters <= b.distanceMeters ? a : b
    }

    private func scheduleCenterZone(reading: SectorReading, now: TimeInterval) {
        guard reading.distanceMeters <= 2.60, reading.proximity != .clear else { return }

        // Continuous exponential distance-to-interval mapping:
        // 2.60m -> ~0.96s (~1.0 Hz)
        // 1.50m -> ~0.41s (~2.4 Hz)
        // 0.90m -> ~0.19s (~5.2 Hz)
        // 0.35m -> ~0.095s (~10.5 Hz)
        let u = max(0.0, min(1.0, Double((reading.distanceMeters - 0.30) / 2.30)))
        var interval = 0.095 + 0.87 * pow(u, 1.55)
        if reading.hardness == .person {
            // Leave room for the two-note person chime to breathe cleanly.
            interval = max(0.20, interval * 1.15)
        }

        let lastTime = lastZonePingTime[.center] ?? 0
        guard now - lastTime >= interval else { return }
        lastZonePingTime[.center] = now

        guard let buffer = bufferFor(hardness: reading.hardness, proximity: reading.proximity) else { return }

        let dist = max(0.35, min(reading.distanceMeters, 2.8))
        let az = reading.azimuthRadians
        centerPlayer.position = AVAudio3DPoint(
            x: sin(az) * dist,
            y: reading.hardness == .person ? 0.12 : 0.0,
            z: -cos(az) * dist
        )
        centerPlayer.scheduleBuffer(buffer, at: nil, options: [], completionHandler: nil)
    }

    private func scheduleSideZone(
        _ zone: Zone,
        reading: SectorReading,
        player: AVAudioPlayerNode,
        now: TimeInterval
    ) {
        let sideRange: Float = (reading.hardness == .person) ? 2.10 : 1.45
        guard reading.distanceMeters <= sideRange, reading.proximity != .clear else { return }

        // Keep peripheral pings calmer so straight-ahead frequency remains crystal clear.
        let u = max(0.0, min(1.0, Double((reading.distanceMeters - 0.35) / Double(sideRange - 0.35))))
        let stagger: TimeInterval = (zone == .left) ? 0.04 : 0.11
        let interval = 0.38 + 0.55 * u + stagger

        let lastTime = lastZonePingTime[zone] ?? 0
        guard now - lastTime >= interval else { return }
        lastZonePingTime[zone] = now

        guard let buffer = bufferFor(hardness: reading.hardness, proximity: reading.proximity) else { return }

        let dist = max(0.40, min(reading.distanceMeters, 2.6))
        let stereoAz = max(-Float.pi / 2.1, min(Float.pi / 2.1, reading.azimuthRadians * 1.45))
        player.position = AVAudio3DPoint(
            x: sin(stereoAz) * dist,
            y: reading.hardness == .person ? 0.12 : 0.0,
            z: -cos(stereoAz) * dist
        )
        player.scheduleBuffer(buffer, at: nil, options: [], completionHandler: nil)
    }

    private func bufferFor(hardness: SurfaceHardness, proximity: ProximityLevel) -> AVAudioPCMBuffer? {
        switch hardness {
        case .hard:
            return hardBuffers[proximity]
        case .soft:
            return softBuffers[proximity]
        case .person:
            return personBuffers[proximity]
        case .unknown:
            return neutralBuffers[proximity]
        }
    }

    private func playDropOffChime() {
        guard let buffer = dropOffBuffer else { return }
        chimePlayer.position = AVAudio3DPoint(x: 0, y: -0.6, z: -0.9)
        chimePlayer.scheduleBuffer(buffer, at: nil, options: [.interrupts], completionHandler: nil)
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
        for player in allPlayers {
            engine.attach(player)
            engine.connect(player, to: environment, format: monoFormat)
        }

        // Keep center distance gauge prominent and side peripheral cues gentle.
        centerPlayer.volume = 1.0
        leftPlayer.volume = 0.50
        rightPlayer.volume = 0.50
        chimePlayer.volume = 0.95

        environment.listenerPosition = AVAudio3DPoint(x: 0, y: 0, z: 0)
        environment.listenerAngularOrientation = AVAudio3DAngularOrientation(yaw: 0, pitch: 0, roll: 0)
        environment.distanceAttenuationParameters.distanceAttenuationModel = .inverse
        environment.distanceAttenuationParameters.referenceDistance = 0.60
        environment.distanceAttenuationParameters.maximumDistance = 4.2
        environment.distanceAttenuationParameters.rolloffFactor = 1.15

        engine.connect(environment, to: engine.mainMixerNode, format: nil)
        engine.mainMixerNode.outputVolume = 0.92
    }

    private func updateSpatialRenderingMode() {
        let headphones = isHeadphonesConnected
        let algo: AVAudio3DMixingRenderingAlgorithm = headphones ? .HRTFHQ : .equalPowerPanning
        for player in allPlayers {
            player.renderingAlgorithm = algo
        }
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
        // 1. HARD: crisp woody/glassy percussive tap
        hardBuffers[.notice] = makeHardKnockBuffer(fundamental: 587.33, duration: 0.050, gain: 0.28)
        hardBuffers[.caution] = makeHardKnockBuffer(fundamental: 783.99, duration: 0.045, gain: 0.36)
        hardBuffers[.stop] = makeHardKnockBuffer(fundamental: 1046.50, duration: 0.038, gain: 0.45)

        // 2. SOFT: warm, pillowy, low-pitched muffled pulse
        softBuffers[.notice] = makeSoftCushionBuffer(fundamental: 196.00, duration: 0.125, gain: 0.32)
        softBuffers[.caution] = makeSoftCushionBuffer(fundamental: 246.94, duration: 0.105, gain: 0.38)
        softBuffers[.stop] = makeSoftCushionBuffer(fundamental: 311.13, duration: 0.085, gain: 0.45)

        // 3. PERSON: warm two-note musical chime
        personBuffers[.notice] = makeTwoToneBuffer(freq1: 440.00, freq2: 554.37, toneDuration: 0.065, gain: 0.30)
        personBuffers[.caution] = makeTwoToneBuffer(freq1: 523.25, freq2: 659.25, toneDuration: 0.060, gain: 0.36)
        personBuffers[.stop] = makeTwoToneBuffer(freq1: 587.33, freq2: 880.00, toneDuration: 0.052, gain: 0.44)

        // 4. UNKNOWN: neutral marimba ping
        neutralBuffers[.notice] = makeMarimbaBuffer(fundamental: 392.00, duration: 0.070, gain: 0.25)
        neutralBuffers[.caution] = makeMarimbaBuffer(fundamental: 523.25, duration: 0.060, gain: 0.32)
        neutralBuffers[.stop] = makeMarimbaBuffer(fundamental: 739.99, duration: 0.050, gain: 0.40)

        dropOffBuffer = makeTwoToneBuffer(freq1: 880, freq2: 440, toneDuration: 0.095, gain: 0.46)
        openPathBuffer = makeTwoToneBuffer(freq1: 523.25, freq2: 783.99, toneDuration: 0.075, gain: 0.32)
    }

    private func makeHardKnockBuffer(fundamental: Double, duration: Double, gain: Float) -> AVAudioPCMBuffer? {
        makeMonoBuffer(duration: duration) { t, _ in
            let attack = min(1.0, t / 0.0015)
            let bodyDecay = exp(-t / (duration * 0.26))
            let partialDecay = exp(-t / (duration * 0.12))
            let wave = sin(2.0 * .pi * fundamental * t) * bodyDecay
                + 0.38 * sin(2.0 * .pi * fundamental * 2.756 * t) * partialDecay
                + 0.14 * sin(2.0 * .pi * fundamental * 4.10 * t) * partialDecay
            return Float(wave * attack) * gain
        }
    }

    private func makeSoftCushionBuffer(fundamental: Double, duration: Double, gain: Float) -> AVAudioPCMBuffer? {
        makeMonoBuffer(duration: duration) { t, total in
            let attackDur = min(0.024, total * 0.30)
            let attack = t < attackDur ? 0.5 * (1.0 - cos(.pi * t / attackDur)) : 1.0
            let releaseStart = total * 0.35
            let decay = t <= releaseStart ? 1.0 : exp(-(t - releaseStart) / (total * 0.32))
            let wave = sin(2.0 * .pi * fundamental * t)
                + 0.08 * sin(2.0 * .pi * fundamental * 2.0 * t)
            return Float(wave * attack * decay) * gain
        }
    }

    private func makeMarimbaBuffer(fundamental: Double, duration: Double, gain: Float) -> AVAudioPCMBuffer? {
        makeMonoBuffer(duration: duration) { t, _ in
            let attack = min(1.0, t / 0.005)
            let decay = exp(-t / (duration * 0.34))
            let wave = sin(2.0 * .pi * fundamental * t)
                + 0.20 * sin(2.0 * .pi * fundamental * 2.0 * t)
            return Float(wave * attack * decay) * gain
        }
    }

    private func makeTwoToneBuffer(
        freq1: Double,
        freq2: Double,
        toneDuration: Double,
        gain: Float
    ) -> AVAudioPCMBuffer? {
        let totalDuration = toneDuration * 2.0
        return makeMonoBuffer(duration: totalDuration) { t, _ in
            let isSecond = t >= toneDuration
            let localT = isSecond ? (t - toneDuration) : t
            let freq = isSecond ? freq2 : freq1

            let attack = min(1.0, localT / 0.006)
            let decay = exp(-localT / (toneDuration * 0.45))
            let wave = sin(2.0 * .pi * freq * localT) + 0.16 * sin(2.0 * .pi * freq * 2.0 * localT)
            return Float(wave * attack * decay) * gain
        }
    }

    private func makeMonoBuffer(
        duration: Double,
        generator: (_ time: Double, _ totalDuration: Double) -> Float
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

        for i in 0 ..< Int(frameCount) {
            let t = Double(i) / sampleRate
            channel[i] = generator(t, duration)
        }
        return buffer
    }
}
