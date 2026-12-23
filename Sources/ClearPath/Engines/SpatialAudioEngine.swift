import AVFoundation
import ClearPathCore
import Foundation
import QuartzCore
import os

/// Continuous real-time 3D stereo sonar synthesizer using `AVAudioSourceNode` + `AVAudioEnvironmentNode`.
/// - Far away (~2.6m): low frequency (~110–140 Hz) and very quiet.
/// - Close (~0.35m): high frequency (~460–760 Hz) and loud.
/// - Clear (> 2.6m): fades smoothly to complete silence.
/// - Material timbres: Soft = pure warm sine, Hard = crisper harmonic tone, Person = warm shimmering musical fifth.
/// - Stairs cues: gentle ascending arpeggio for Stairs Up, urgent descending arpeggio for Stairs Down.
final class SpatialAudioEngine: NSObject {
    private struct ToneTarget: Sendable {
        var frequency: Double = 180.0
        var amplitude: Double = 0.0
        /// 0.0 = pure soft sine, 1.0 = crisp hard harmonic blend
        var hardBlend: Double = 0.5
        /// 0.0 = inanimate object, 1.0 = warm person fifth shimmer
        var personBlend: Double = 0.0
    }

    /// Encapsulates a single glitch-free continuous tone oscillator with per-sample parameter slewing.
    private final class ContinuousOscillator: @unchecked Sendable {
        private let lock = OSAllocatedUnfairLock(initialState: ToneTarget())
        private let sampleRate: Double

        private var phase: Double = 0
        private var fifthPhase: Double = 0
        private var lfoPhase: Double = 0
        private var currentFreq: Double = 180.0
        private var currentAmp: Double = 0.0
        private var currentHard: Double = 0.5
        private var currentPerson: Double = 0.0

        init(sampleRate: Double) {
            self.sampleRate = sampleRate
        }

        func setTarget(_ target: ToneTarget) {
            lock.withLock { $0 = target }
        }

        func silence() {
            lock.withLock { $0.amplitude = 0.0 }
        }

        func makeSourceNode(format: AVAudioFormat) -> AVAudioSourceNode {
            AVAudioSourceNode(format: format) { [weak self] _, _, frameCount, audioBufferList -> OSStatus in
                guard let self else { return noErr }
                let abl = UnsafeMutableAudioBufferListPointer(audioBufferList)
                guard let buffer = abl.first,
                      let out = buffer.mData?.assumingMemoryBound(to: Float.self) else {
                    return noErr
                }

                let target = self.lock.withLock { $0 }
                let twoPi = 2.0 * Double.pi
                let invRate = 1.0 / self.sampleRate
                let ampSlew = 0.0022
                let freqSlew = 0.0018
                let timbreSlew = 0.0020

                for i in 0 ..< Int(frameCount) {
                    self.currentAmp += (target.amplitude - self.currentAmp) * ampSlew
                    self.currentFreq += (target.frequency - self.currentFreq) * freqSlew
                    self.currentHard += (target.hardBlend - self.currentHard) * timbreSlew
                    self.currentPerson += (target.personBlend - self.currentPerson) * timbreSlew

                    if self.currentAmp < 0.0002 {
                        out[i] = 0.0
                        continue
                    }

                    let f = self.currentFreq
                    self.phase += twoPi * f * invRate
                    if self.phase >= twoPi { self.phase -= twoPi }

                    self.fifthPhase += twoPi * (f * 1.5) * invRate
                    if self.fifthPhase >= twoPi { self.fifthPhase -= twoPi }

                    self.lfoPhase += twoPi * 4.2 * invRate
                    if self.lfoPhase >= twoPi { self.lfoPhase -= twoPi }

                    // Pure warm sine (Soft)
                    let softWave = sin(self.phase)
                    // Brighter resonant harmonic sheen (Hard)
                    let hardWave = 0.68 * sin(self.phase)
                        + 0.22 * sin(2.0 * self.phase)
                        + 0.10 * sin(3.0 * self.phase)
                    // Warm shimmering musical fifth (Person)
                    let shimmer = 0.85 + 0.15 * sin(self.lfoPhase)
                    let personWave = 0.65 * sin(self.phase) + 0.32 * sin(self.fifthPhase) * shimmer

                    let inanimate = softWave * (1.0 - self.currentHard) + hardWave * self.currentHard
                    let mixed = inanimate * (1.0 - self.currentPerson) + personWave * self.currentPerson

                    out[i] = Float(mixed * self.currentAmp)
                }
                return noErr
            }
        }
    }

    private let engine = AVAudioEngine()
    private let environment = AVAudioEnvironmentNode()
    private let sampleRate: Double = 44_100

    private let centerOsc: ContinuousOscillator
    private let leftOsc: ContinuousOscillator
    private let rightOsc: ContinuousOscillator
    private let beaconOsc: ContinuousOscillator

    private var centerNode: AVAudioSourceNode!
    private var leftNode: AVAudioSourceNode!
    private var rightNode: AVAudioSourceNode!
    private var beaconNode: AVAudioSourceNode!
    private let chimePlayer = AVAudioPlayerNode()

    private var stairsUpBuffer: AVAudioPCMBuffer?
    private var stairsDownBuffer: AVAudioPCMBuffer?
    private var glassBuffer: AVAudioPCMBuffer?
    private var arrivalBuffer: AVAudioPCMBuffer?
    private var openPathBuffer: AVAudioPCMBuffer?
    private var previewHardBuffer: AVAudioPCMBuffer?
    private var previewSoftBuffer: AVAudioPCMBuffer?
    private var previewPersonBuffer: AVAudioPCMBuffer?

    private var isStarted = false
    private var lastStairChimeTime: TimeInterval = 0
    private var lastGlassChimeTime: TimeInterval = 0

    var onRouteChanged: ((Bool) -> Void)?

    override init() {
        self.centerOsc = ContinuousOscillator(sampleRate: sampleRate)
        self.leftOsc = ContinuousOscillator(sampleRate: sampleRate)
        self.rightOsc = ContinuousOscillator(sampleRate: sampleRate)
        self.beaconOsc = ContinuousOscillator(sampleRate: sampleRate)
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
            if !chimePlayer.isPlaying { chimePlayer.play() }
            isStarted = true
        } catch {
            isStarted = false
        }
    }

    func stop() {
        silenceContinuousTones()
        chimePlayer.stop()
        if engine.isRunning {
            engine.stop()
        }
        isStarted = false
    }

    func silenceObstacleTones() {
        centerOsc.silence()
        leftOsc.silence()
        rightOsc.silence()
    }

    func silenceContinuousTones() {
        silenceObstacleTones()
        beaconOsc.silence()
    }

    /// Plays staircase, drop-off, and glass/mirror hazard chimes independently of obstacle sonar.
    func playHazardChimesIfNeeded(snapshot: SpatialSnapshot) {
        guard snapshot.trackingGood else { return }
        if !isStarted || !engine.isRunning { start() }
        let now = CACurrentMediaTime()

        if snapshot.stairsState == .stairsDownAhead || snapshot.dropOff == .confirmed {
            if now - lastStairChimeTime >= 1.65 {
                lastStairChimeTime = now
                playChime(stairsDownBuffer, position: AVAudio3DPoint(x: 0, y: -0.6, z: -0.9))
            }
        } else if snapshot.stairsState == .stairsUpAhead || snapshot.stairsState == .stairsAhead {
            if now - lastStairChimeTime >= 2.40 {
                lastStairChimeTime = now
                playChime(stairsUpBuffer, position: AVAudio3DPoint(x: 0, y: 0.45, z: -1.0))
            }
        } else if snapshot.glassHazard != .none {
            if now - lastGlassChimeTime >= 2.40 {
                lastGlassChimeTime = now
                playChime(glassBuffer, position: AVAudio3DPoint(x: 0, y: 0.1, z: -0.95))
            }
        }
    }

    /// Drives the pure-tonal navigation beacon:
    /// - On heading (`|error| <= 14°`): completely silent.
    /// - Off heading (`|error| > 14°`): clear, unmistakable stereo tone placed in the ear to turn toward,
    ///   getting louder and higher the further off-heading you are, with environment material qualities.
    func updateNavigationBeacon(
        state: ActiveNavigationState?,
        environmentHardness: SurfaceHardness,
        enabled: Bool
    ) {
        guard enabled, let nav = state, !nav.hasArrived else {
            beaconOsc.silence()
            return
        }
        if !isStarted || !engine.isRunning {
            start()
        }

        guard !nav.isOnHeading else {
            beaconOsc.silence()
            return
        }

        let errRad = nav.headingErrorRadians
        let absErr = abs(errRad)
        let deadzone = IndoorPathfinder.onHeadingToleranceRadians
        let offRatio = max(0.0, min(1.0, Double((absErr - deadzone) / (Float.pi - deadzone))))

        let hardBlend: Double
        let personBlend: Double
        switch environmentHardness {
        case .soft:
            hardBlend = 0.0
            personBlend = 0.0
        case .person:
            hardBlend = 0.25
            personBlend = 1.0
        case .hard:
            hardBlend = 1.0
            personBlend = 0.0
        case .unknown:
            hardBlend = 0.45
            personBlend = 0.0
        }

        // Smooth pitch rise (210 Hz slightly off -> 620 Hz turned opposite) and bold quiet->loud ramp.
        let frequency = 210.0 * pow(2.95, offRatio)
        let amplitude = 0.09 + 0.42 * pow(offRatio, 1.15)

        // Spatialize strongly into the ear to turn toward at close reference distance (~0.8m) so it's loud and clear.
        let panSign: Float = errRad < 0 ? -1.0 : 1.0
        let lateral = panSign * min(0.85, 0.45 + Float(offRatio) * 0.40)
        let forwardZ = -max(0.25, 0.70 * cos(min(absErr, Float.pi / 2.0)))
        beaconNode.position = AVAudio3DPoint(x: lateral, y: 0.10, z: forwardZ)

        beaconOsc.setTarget(
            ToneTarget(
                frequency: frequency,
                amplitude: amplitude,
                hardBlend: hardBlend,
                personBlend: personBlend
            )
        )
    }

    func playArrivalChime() {
        if !isStarted || !engine.isRunning { start() }
        playChime(arrivalBuffer, position: AVAudio3DPoint(x: 0, y: 0.2, z: -1.0))
    }

    /// Updates continuous 3D obstacle tones and hazard chimes (never silences `beaconOsc`!).
    func process(snapshot: SpatialSnapshot, enabled: Bool) {
        guard enabled, snapshot.trackingGood else {
            silenceObstacleTones()
            return
        }
        if !isStarted || !engine.isRunning {
            start()
        }

        playHazardChimesIfNeeded(snapshot: snapshot)

        // Primary continuous tone straight ahead (low & quiet when far -> high & loud when close).
        let centerReading = snapshot.sectors[Sector.center.rawValue]
        updateChannel(
            oscillator: centerOsc,
            node: centerNode,
            reading: centerReading,
            maxRange: 2.60,
            maxAmplitude: 0.36,
            stereoSpread: 1.15
        )

        let leftReading = closer(snapshot.sectors[Sector.farLeft.rawValue], snapshot.sectors[Sector.left.rawValue])
        let rightReading = closer(snapshot.sectors[Sector.right.rawValue], snapshot.sectors[Sector.farRight.rawValue])

        let leftRange: Float = (leftReading.hardness == .person) ? 1.85 : 1.25
        let rightRange: Float = (rightReading.hardness == .person) ? 1.85 : 1.25

        updateChannel(
            oscillator: leftOsc,
            node: leftNode,
            reading: leftReading,
            maxRange: leftRange,
            maxAmplitude: 0.13,
            stereoSpread: 1.45
        )
        updateChannel(
            oscillator: rightOsc,
            node: rightNode,
            reading: rightReading,
            maxRange: rightRange,
            maxAmplitude: 0.13,
            stereoSpread: 1.45
        )
    }

    func playOpenPathBeacon(azimuthRadians: Float) {
        if !isStarted || !engine.isRunning { start() }
        let dist: Float = 1.4
        playChime(
            openPathBuffer,
            position: AVAudio3DPoint(x: sin(azimuthRadians) * dist, y: 0.15, z: -cos(azimuthRadians) * dist)
        )
    }

    func playSampleTone(hardness: SurfaceHardness, azimuthRadians: Float = 0.0) {
        if !isStarted || !engine.isRunning { start() }
        let buf: AVAudioPCMBuffer?
        switch hardness {
        case .hard, .unknown: buf = previewHardBuffer
        case .soft: buf = previewSoftBuffer
        case .person: buf = previewPersonBuffer
        }
        let dist: Float = 1.0
        playChime(
            buf,
            position: AVAudio3DPoint(x: sin(azimuthRadians) * dist, y: 0.0, z: -cos(azimuthRadians) * dist)
        )
    }

    private func closer(_ a: SectorReading, _ b: SectorReading) -> SectorReading {
        a.distanceMeters <= b.distanceMeters ? a : b
    }

    private func updateChannel(
        oscillator: ContinuousOscillator,
        node: AVAudioSourceNode,
        reading: SectorReading,
        maxRange: Float,
        maxAmplitude: Double,
        stereoSpread: Float
    ) {
        let d = reading.distanceMeters
        guard d <= maxRange, reading.proximity != .clear else {
            oscillator.silence()
            return
        }

        // Closeness: 0.0 at maxRange (far) -> 1.0 at 0.30m (very close)
        let closeness = max(0.0, min(1.0, Double((maxRange - d) / max(0.25, maxRange - 0.30))))

        // Smooth exponential pitch glide + quiet-to-loud amplitude ramp
        let frequency: Double
        let hardBlend: Double
        let personBlend: Double

        switch reading.hardness {
        case .soft:
            // Warm, softer, lower pitch register
            frequency = 110.0 * pow(4.0, closeness) // 110 Hz (far) -> 440 Hz (close)
            hardBlend = 0.0
            personBlend = 0.0
        case .person:
            // Melodic register with warm musical fifth shimmer
            frequency = 210.0 * pow(2.6, closeness) // 210 Hz -> 546 Hz
            hardBlend = 0.25
            personBlend = 1.0
        case .hard:
            // Brighter, crisper harmonic tone across wide range
            frequency = 140.0 * pow(5.4, closeness) // 140 Hz (far) -> 756 Hz (close)
            hardBlend = 1.0
            personBlend = 0.0
        case .unknown:
            frequency = 130.0 * pow(4.8, closeness)
            hardBlend = 0.45
            personBlend = 0.0
        }

        let amplitude = 0.028 + (maxAmplitude - 0.028) * pow(closeness, 1.75)

        let az = max(-Float.pi / 2.1, min(Float.pi / 2.1, reading.azimuthRadians * stereoSpread))
        let spatialDist = max(0.35, min(d, 2.8))
        node.position = AVAudio3DPoint(
            x: sin(az) * spatialDist,
            y: reading.hardness == .person ? 0.12 : 0.0,
            z: -cos(az) * spatialDist
        )

        oscillator.setTarget(
            ToneTarget(
                frequency: frequency,
                amplitude: amplitude,
                hardBlend: hardBlend,
                personBlend: personBlend
            )
        )
    }

    private func playChime(_ buffer: AVAudioPCMBuffer?, position: AVAudio3DPoint) {
        guard let buffer else { return }
        chimePlayer.position = position
        chimePlayer.scheduleBuffer(buffer, at: nil, options: [.interrupts], completionHandler: nil)
    }

    private func configureAudioSession() {
        let session = AVAudioSession.sharedInstance()
        do {
            try session.setCategory(.playback, mode: .default, options: [.mixWithOthers])
            try session.setActive(true)
        } catch {
            // Non-fatal
        }
    }

    private func setupGraph() {
        let monoFormat = AVAudioFormat(standardFormatWithSampleRate: sampleRate, channels: 1)!

        centerNode = centerOsc.makeSourceNode(format: monoFormat)
        leftNode = leftOsc.makeSourceNode(format: monoFormat)
        rightNode = rightOsc.makeSourceNode(format: monoFormat)
        beaconNode = beaconOsc.makeSourceNode(format: monoFormat)

        engine.attach(environment)
        engine.attach(centerNode)
        engine.attach(leftNode)
        engine.attach(rightNode)
        engine.attach(beaconNode)
        engine.attach(chimePlayer)

        engine.connect(centerNode, to: environment, format: monoFormat)
        engine.connect(leftNode, to: environment, format: monoFormat)
        engine.connect(rightNode, to: environment, format: monoFormat)
        engine.connect(beaconNode, to: environment, format: monoFormat)
        engine.connect(chimePlayer, to: environment, format: monoFormat)

        environment.listenerPosition = AVAudio3DPoint(x: 0, y: 0, z: 0)
        environment.listenerAngularOrientation = AVAudio3DAngularOrientation(yaw: 0, pitch: 0, roll: 0)
        environment.distanceAttenuationParameters.distanceAttenuationModel = .inverse
        environment.distanceAttenuationParameters.referenceDistance = 0.70
        environment.distanceAttenuationParameters.maximumDistance = 4.5
        environment.distanceAttenuationParameters.rolloffFactor = 0.85

        engine.connect(environment, to: engine.mainMixerNode, format: nil)
        engine.mainMixerNode.outputVolume = 0.90
    }

    private func updateSpatialRenderingMode() {
        let headphones = isHeadphonesConnected
        let algo: AVAudio3DMixingRenderingAlgorithm = headphones ? .HRTFHQ : .equalPowerPanning
        centerNode.renderingAlgorithm = algo
        leftNode.renderingAlgorithm = algo
        rightNode.renderingAlgorithm = algo
        beaconNode.renderingAlgorithm = algo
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
        stairsUpBuffer = makeArpeggioBuffer(freqs: [523.25, 659.25, 783.99], stepDuration: 0.08, gain: 0.34)
        stairsDownBuffer = makeArpeggioBuffer(freqs: [880.0, 659.25, 440.0], stepDuration: 0.085, gain: 0.42)
        // High crystalline shimmer interval for mirrors and windows/glass.
        glassBuffer = makeArpeggioBuffer(freqs: [1567.98, 2093.00], stepDuration: 0.065, gain: 0.24)
        arrivalBuffer = makeArpeggioBuffer(freqs: [523.25, 659.25, 783.99, 1046.50], stepDuration: 0.085, gain: 0.36)
        openPathBuffer = makeArpeggioBuffer(freqs: [523.25, 783.99], stepDuration: 0.075, gain: 0.30)

        // 0.65s sweeping previews so the user can hear far->close continuous pitch & timbre!
        previewHardBuffer = makeSweepPreviewBuffer(startFreq: 180, endFreq: 560, hardBlend: 1.0, personBlend: 0.0)
        previewSoftBuffer = makeSweepPreviewBuffer(startFreq: 120, endFreq: 340, hardBlend: 0.0, personBlend: 0.0)
        previewPersonBuffer = makeSweepPreviewBuffer(startFreq: 240, endFreq: 420, hardBlend: 0.25, personBlend: 1.0)
    }

    private func makeSweepPreviewBuffer(
        startFreq: Double,
        endFreq: Double,
        hardBlend: Double,
        personBlend: Double
    ) -> AVAudioPCMBuffer? {
        let duration = 0.65
        guard let format = AVAudioFormat(standardFormatWithSampleRate: sampleRate, channels: 1) else { return nil }
        let frames = AVAudioFrameCount(sampleRate * duration)
        guard let buffer = AVAudioPCMBuffer(pcmFormat: format, frameCapacity: frames),
              let out = buffer.floatChannelData?[0] else { return nil }
        buffer.frameLength = frames

        var phase = 0.0
        var fifthPhase = 0.0
        let twoPi = 2.0 * Double.pi
        for i in 0 ..< Int(frames) {
            let p = Double(i) / Double(frames)
            let freq = startFreq * pow(endFreq / startFreq, p)
            phase += twoPi * freq / sampleRate
            fifthPhase += twoPi * (freq * 1.5) / sampleRate

            let fadeIn = min(1.0, p / 0.10)
            let fadeOut = min(1.0, (1.0 - p) / 0.15)
            let amp = (0.08 + 0.26 * p) * fadeIn * fadeOut

            let softW = sin(phase)
            let hardW = 0.68 * sin(phase) + 0.22 * sin(2.0 * phase) + 0.10 * sin(3.0 * phase)
            let personW = 0.65 * sin(phase) + 0.32 * sin(fifthPhase)
            let inanimate = softW * (1.0 - hardBlend) + hardW * hardBlend
            let mixed = inanimate * (1.0 - personBlend) + personW * personBlend
            out[i] = Float(mixed * amp)
        }
        return buffer
    }

    private func makeArpeggioBuffer(freqs: [Double], stepDuration: Double, gain: Float) -> AVAudioPCMBuffer? {
        let total = stepDuration * Double(freqs.count)
        guard let format = AVAudioFormat(standardFormatWithSampleRate: sampleRate, channels: 1) else { return nil }
        let frames = AVAudioFrameCount(sampleRate * total)
        guard let buffer = AVAudioPCMBuffer(pcmFormat: format, frameCapacity: frames),
              let out = buffer.floatChannelData?[0] else { return nil }
        buffer.frameLength = frames

        let stepFrames = Int(sampleRate * stepDuration)
        for i in 0 ..< Int(frames) {
            let idx = min(freqs.count - 1, i / max(1, stepFrames))
            let localIdx = i - idx * stepFrames
            let t = Double(localIdx) / sampleRate
            let attack = min(1.0, t / 0.006)
            let decay = exp(-t / (stepDuration * 0.45))
            let wave = sin(2.0 * .pi * freqs[idx] * t) + 0.16 * sin(4.0 * .pi * freqs[idx] * t)
            out[i] = Float(wave * attack * decay) * gain
        }
        return buffer
    }
}
