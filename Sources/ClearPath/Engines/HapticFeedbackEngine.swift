import ClearPathCore
import CoreHaptics
import Foundation
import QuartzCore

/// Core Haptics tactile warning engine with distinct patterns for proximity, stop, drop-off, and gestures.
final class HapticFeedbackEngine {
    private var engine: CHHapticEngine?
    private let supportsHaptics: Bool
    private var lastPulseTime: TimeInterval = 0
    private var lastDropOffTime: TimeInterval = 0
    private var lastStepUpTime: TimeInterval = 0

    init() {
        self.supportsHaptics = CHHapticEngine.capabilitiesForHardware().supportsHaptics
        prepareEngine()
    }

    func prepareEngine() {
        guard supportsHaptics else { return }
        do {
            let hapticEngine = try CHHapticEngine()
            hapticEngine.isAutoShutdownEnabled = false
            hapticEngine.resetHandler = { [weak self] in
                try? self?.engine?.start()
            }
            hapticEngine.stoppedHandler = { [weak self] _ in
                try? self?.engine?.start()
            }
            try hapticEngine.start()
            self.engine = hapticEngine
        } catch {
            self.engine = nil
        }
    }

    func stop() {
        engine?.stop(completionHandler: nil)
    }

    func process(snapshot: SpatialSnapshot, enabled: Bool) {
        guard enabled, supportsHaptics, snapshot.trackingGood else { return }

        let now = CACurrentMediaTime()

        // Urgent triple descending pulse for drop-off / stairs down.
        if snapshot.dropOff == .confirmed {
            if now - lastDropOffTime >= 0.75 {
                lastDropOffTime = now
                playDropOffWarning()
            }
            return
        }

        if snapshot.stepUpDetected && now - lastStepUpTime >= 1.5 {
            lastStepUpTime = now
            playStepUpCue()
        }

        guard snapshot.nearestProximity != .clear else { return }

        let interval = pulseInterval(for: snapshot.nearestDistanceMeters, level: snapshot.nearestProximity)
        guard now - lastPulseTime >= interval else { return }
        lastPulseTime = now

        switch snapshot.nearestProximity {
        case .clear:
            break
        case .notice:
            playTransient(intensity: 0.35, sharpness: 0.25)
        case .caution:
            playTransient(intensity: 0.68, sharpness: 0.55)
        case .stop:
            playStopDoubleKnock()
        }
    }

    func playGestureConfirm() {
        playTransient(intensity: 0.55, sharpness: 0.80)
    }

    func playPauseToggle(paused: Bool) {
        guard supportsHaptics else { return }
        ensureStarted()
        let e1 = CHHapticEvent(
            eventType: .hapticTransient,
            parameters: [
                CHHapticEventParameter(parameterID: .hapticIntensity, value: paused ? 0.75 : 0.45),
                CHHapticEventParameter(parameterID: .hapticSharpness, value: 0.7)
            ],
            relativeTime: 0
        )
        let e2 = CHHapticEvent(
            eventType: .hapticTransient,
            parameters: [
                CHHapticEventParameter(parameterID: .hapticIntensity, value: paused ? 0.40 : 0.85),
                CHHapticEventParameter(parameterID: .hapticSharpness, value: 0.8)
            ],
            relativeTime: 0.11
        )
        playEvents([e1, e2])
    }

    private func playStopDoubleKnock() {
        let e1 = CHHapticEvent(
            eventType: .hapticTransient,
            parameters: [
                CHHapticEventParameter(parameterID: .hapticIntensity, value: 0.95),
                CHHapticEventParameter(parameterID: .hapticSharpness, value: 0.85)
            ],
            relativeTime: 0
        )
        let e2 = CHHapticEvent(
            eventType: .hapticTransient,
            parameters: [
                CHHapticEventParameter(parameterID: .hapticIntensity, value: 1.0),
                CHHapticEventParameter(parameterID: .hapticSharpness, value: 0.95)
            ],
            relativeTime: 0.085
        )
        playEvents([e1, e2])
    }

    private func playDropOffWarning() {
        let events: [CHHapticEvent] = [
            CHHapticEvent(
                eventType: .hapticContinuous,
                parameters: [
                    CHHapticEventParameter(parameterID: .hapticIntensity, value: 1.0),
                    CHHapticEventParameter(parameterID: .hapticSharpness, value: 0.9)
                ],
                relativeTime: 0.0,
                duration: 0.12
            ),
            CHHapticEvent(
                eventType: .hapticContinuous,
                parameters: [
                    CHHapticEventParameter(parameterID: .hapticIntensity, value: 0.9),
                    CHHapticEventParameter(parameterID: .hapticSharpness, value: 0.5)
                ],
                relativeTime: 0.17,
                duration: 0.12
            ),
            CHHapticEvent(
                eventType: .hapticContinuous,
                parameters: [
                    CHHapticEventParameter(parameterID: .hapticIntensity, value: 0.8),
                    CHHapticEventParameter(parameterID: .hapticSharpness, value: 0.2)
                ],
                relativeTime: 0.34,
                duration: 0.16
            )
        ]
        playEvents(events)
    }

    private func playStepUpCue() {
        let e1 = CHHapticEvent(
            eventType: .hapticTransient,
            parameters: [
                CHHapticEventParameter(parameterID: .hapticIntensity, value: 0.5),
                CHHapticEventParameter(parameterID: .hapticSharpness, value: 0.3)
            ],
            relativeTime: 0
        )
        let e2 = CHHapticEvent(
            eventType: .hapticTransient,
            parameters: [
                CHHapticEventParameter(parameterID: .hapticIntensity, value: 0.8),
                CHHapticEventParameter(parameterID: .hapticSharpness, value: 0.9)
            ],
            relativeTime: 0.09
        )
        playEvents([e1, e2])
    }

    private func playTransient(intensity: Float, sharpness: Float) {
        let event = CHHapticEvent(
            eventType: .hapticTransient,
            parameters: [
                CHHapticEventParameter(parameterID: .hapticIntensity, value: intensity),
                CHHapticEventParameter(parameterID: .hapticSharpness, value: sharpness)
            ],
            relativeTime: 0
        )
        playEvents([event])
    }

    private func playEvents(_ events: [CHHapticEvent]) {
        guard supportsHaptics else { return }
        ensureStarted()
        guard let engine = engine else { return }
        do {
            let pattern = try CHHapticPattern(events: events, parameters: [])
            let player = try engine.makePlayer(withPattern: pattern)
            try player.start(atTime: CHHapticTimeImmediate)
        } catch {
            // Re-prepare if the haptic server restarted.
            prepareEngine()
        }
    }

    private func ensureStarted() {
        if engine == nil {
            prepareEngine()
        } else {
            try? engine?.start()
        }
    }

    private func pulseInterval(for distanceMeters: Float, level: ProximityLevel) -> TimeInterval {
        switch level {
        case .clear:
            return 2.0
        case .notice:
            return 0.85
        case .caution:
            let t = max(0, min(1, Double((distanceMeters - 0.75) / 0.60)))
            return 0.32 + t * 0.25
        case .stop:
            return 0.28
        }
    }
}
