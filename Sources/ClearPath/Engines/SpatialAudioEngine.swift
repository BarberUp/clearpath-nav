import AVFoundation
import ClearPathCore
import Foundation
import QuartzCore

/// Multi-zone 3D spatial audio engine using AVAudioEnvironmentNode.
/// Emits distinct stereo-located acoustic timbres simultaneously for Left, Center, and Right zones:
/// - Hard objects: crisp, bright woody/glassy percussive knock
/// - Soft objects: warm, cushioned, low-pitched mellow pulse
/// - People: warm, friendly two-note harmonic chime
final class SpatialAudioEngine: NSObject {
    private enum Zone: Int, CaseIterable {
        case left = 0
        case center = 1
        case right = 2

        var staggerOffset: TimeInterval {
            switch self {
            case .left: return 0.0
            case .center: return 0.06
            case .right: return 0.12
            }
        }
    }

    private let engine = AVAudioEngine()
    private let environment = AVAudioEnvironmentNode()
    private let leftPlayer = AVAudioPlayerNode()
    private let centerPlayer = AVAudioPlayerNode()
    private let rightPlayer = AVAudioPlayerNode()
    private let chimePlayer = AVAudioPlayerNode()

    private let sampleRate: Double = 44_100

    // Material-specific buffers indexed by ProximityLevel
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

    /// Drives independent Left / Center / Right 3D stereo sonar pings matched to Hard, Soft, or Person timbres.
    func process(snapshot: SpatialSnapshot, enabled: Bool) {
        guard enabled, snapshot.trackingGood else { return }
        if !isStarted || !engine.isRunning {
            start()
        }

        let now = CACurrentMediaTime()

        // High-priority descending chime for confirmed drop-offs.
        if snapshot.dropOff == .confirmed {
            if now - lastDropOffTime >= 0.85 {
                lastDropOffTime = now
                playDropOffChime()
            }
            return
        }

        // Collapse 5 sectors into 3 stereo zones (Left, Center, Right), keeping the closest reading per zone.
        let leftReading = closer(snapshot.sectors[Sector.farLeft.rawValue], snapshot.sectors[Sector.left.rawValue])
        let centerReading = snapshot.sectors[Sector.center.rawValue]
        let rightReading = closer(snapshot.sectors[Sector.right.rawValue], snapshot.sectors[Sector.farRight.rawValue])

        scheduleZone(.left, reading: leftReading, player: leftPlayer, now: now)
        scheduleZone(.center, reading: centerReading, player: centerPlayer, now: now)
        scheduleZone(.right, reading: rightReading, player: rightPlayer, now: now)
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

    /// Plays a preview tone in stereo space so the user can learn Hard vs. Soft vs. Person sounds.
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

    private func scheduleZone(
        _ zone: Zone,
        reading: SectorReading,
        player: AVAudioPlayerNode,
        now: TimeInterval
    ) {
        guard reading.proximity != .clear else { return }

        let interval = sonarInterval(
            for: reading.distanceMeters,
            level: reading.proximity,
            hardness: reading.hardness
        )
        let lastTime = lastZonePingTime[zone] ?? 0
        guard now - lastTime >= interval + zone.staggerOffset else { return }
        lastZonePingTime[zone] = now

        guard let buffer = bufferFor(hardness: reading.hardness, proximity: reading.proximity) else { return }

        // Exaggerate stereo separation slightly on headphones so Left/Center/Right feel unmistakably distinct.
        let dist = max(0.35, min(reading.distanceMeters, 3.0))
        let stereoAz = max(-Float.pi / 2.2, min(Float.pi / 2.2, reading.azimuthRadians * 1.35))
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

    private func sonarInterval(
        for distanceMeters: Float,
        level: ProximityLevel,
        hardness: SurfaceHardness
    ) -> TimeInterval {
        // People and soft items ping at a slightly gentler, more musical cadence than hard collision threats.
        let cadenceScale: Double = (hardness == .soft) ? 1.18 : (hardness == .person ? 1.25 : 1.0)
        let base: TimeInterval
        switch level {
        case .clear:
            base = 2.0
        case .notice:
            let t = max(0, min(1, Double((distanceMeters - 1.35) / 1.05)))
            base = 0.58 + t * 0.42
        case .caution:
            let t = max(0, min(1, Double((distanceMeters - 0.70) / 0.65)))
            base = 0.28 + t * 0.26
        case .stop:
            let t = max(0, min(1, Double((distanceMeters - 0.25) / 0.45)))
            base = 0.16 + t * 0.09
        }
        return base * cadenceScale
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

        environment.listenerPosition = AVAudio3DPoint(x: 0, y: 0, z: 0)
        environment.listenerAngularOrientation = AVAudio3DAngularOrientation(yaw: 0, pitch: 0, roll: 0)
        environment.distanceAttenuationParameters.distanceAttenuationModel = .inverse
        environment.distanceAttenuationParameters.referenceDistance = 0.60
        environment.distanceAttenuationParameters.maximumDistance = 4.2
        environment.distanceAttenuationParameters.rolloffFactor = 1.20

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
        // 1. HARD objects: crisp, woody/glassy click-knock (fast 1.5ms attack + bright inharmonic partial).
        hardBuffers[.notice] = makeHardKnockBuffer(fundamental: 587.33, duration: 0.052, gain: 0.28)
        hardBuffers[.caution] = makeHardKnockBuffer(fundamental: 783.99, duration: 0.048, gain: 0.36)
        hardBuffers[.stop] = makeHardKnockBuffer(fundamental: 1046.50, duration: 0.042, gain: 0.45)

        // 2. SOFT objects: warm, cushioned, muted low hum (slow 24ms soft swell, pure warm fundamental).
        softBuffers[.notice] = makeSoftCushionBuffer(fundamental: 196.00, duration: 0.130, gain: 0.30)
        softBuffers[.caution] = makeSoftCushionBuffer(fundamental: 246.94, duration: 0.115, gain: 0.36)
        softBuffers[.stop] = makeSoftCushionBuffer(fundamental: 311.13, duration: 0.095, gain: 0.44)

        // 3. PERSON: friendly, unmistakable warm two-note musical chime.
        personBuffers[.notice] = makeTwoToneBuffer(freq1: 440.00, freq2: 554.37, toneDuration: 0.068, gain: 0.30)
        personBuffers[.caution] = makeTwoToneBuffer(freq1: 523.25, freq2: 659.25, toneDuration: 0.062, gain: 0.36)
        personBuffers[.stop] = makeTwoToneBuffer(freq1: 587.33, freq2: 880.00, toneDuration: 0.055, gain: 0.44)

        // 4. UNKNOWN objects: balanced warm marimba tone between hard and soft.
        neutralBuffers[.notice] = makeMarimbaBuffer(fundamental: 392.00, duration: 0.075, gain: 0.25)
        neutralBuffers[.caution] = makeMarimbaBuffer(fundamental: 523.25, duration: 0.065, gain: 0.32)
        neutralBuffers[.stop] = makeMarimbaBuffer(fundamental: 739.99, duration: 0.055, gain: 0.40)

        // 5. Special cues
        dropOffBuffer = makeTwoToneBuffer(freq1: 880, freq2: 440, toneDuration: 0.095, gain: 0.46)
        openPathBuffer = makeTwoToneBuffer(freq1: 523.25, freq2: 783.99, toneDuration: 0.075, gain: 0.32)
    }

    /// Crisp woody/glassy percussive tap for HARD objects (walls, doors, tables, counters).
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

    /// Warm, pillowy, low-pitched muffled tone for SOFT objects (couches, beds, pillows, curtains, plants).
    private func makeSoftCushionBuffer(fundamental: Double, duration: Double, gain: Float) -> AVAudioPCMBuffer? {
        makeMonoBuffer(duration: duration) { t, total in
            // Smooth Hann-like raised-cosine soft swell so there is zero percussive click.
            let attackDur = min(0.026, total * 0.30)
            let attack = t < attackDur ? 0.5 * (1.0 - cos(.pi * t / attackDur)) : 1.0
            let releaseStart = total * 0.35
            let decay = t <= releaseStart ? 1.0 : exp(-(t - releaseStart) / (total * 0.32))
            let wave = sin(2.0 * .pi * fundamental * t)
                + 0.08 * sin(2.0 * .pi * fundamental * 2.0 * t)
            return Float(wave * attack * decay) * gain
        }
    }

    /// Neutral balanced marimba ping when material is unknown.
    private func makeMarimbaBuffer(fundamental: Double, duration: Double, gain: Float) -> AVAudioPCMBuffer? {
        makeMonoBuffer(duration: duration) { t, _ in
            let attack = min(1.0, t / 0.005)
            let decay = exp(-t / (duration * 0.34))
            let wave = sin(2.0 * .pi * fundamental * t)
                + 0.20 * sin(2.0 * .pi * fundamental * 2.0 * t)
            return Float(wave * attack * decay) * gain
        }
    }

    /// Crisp two-note interval (warm fifth for Person, descending octave for Drop-off, ascending fifth for Open Path).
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
