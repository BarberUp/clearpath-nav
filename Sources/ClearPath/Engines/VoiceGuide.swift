import AVFoundation
import ClearPathCore
import Foundation
import QuartzCore
import UIKit

/// Calm, debounced voice assistant that plays nicely with iOS VoiceOver.
/// Queries `synthesizer.isSpeaking` live (with an automatic timeout guardrail) so speech state
/// can NEVER get stuck `true` and mute sonar or navigation audio.
@MainActor
final class VoiceGuide: NSObject, AVSpeechSynthesizerDelegate {
    private let synthesizer = AVSpeechSynthesizer()
    private var lastAutoCueTime: TimeInterval = 0
    private var lastAutoText: String = ""
    private var lastUrgentTime: TimeInterval = 0
    private var speechStartTime: TimeInterval = 0
    private var expectedMaxDuration: TimeInterval = 0

    var onSpoken: ((String) -> Void)?
    var onSpeakingStateChanged: ((Bool) -> Void)?

    /// Live speaking status backed directly by `AVSpeechSynthesizer` with a safety expiration guard.
    var isCurrentlySpeaking: Bool {
        if UIAccessibility.isVoiceOverRunning { return false }
        if !synthesizer.isSpeaking { return false }
        // Guardrail: if iOS ever fails to clear synthesizer state, auto-release after expected duration.
        if expectedMaxDuration > 0 && (CACurrentMediaTime() - speechStartTime) > expectedMaxDuration {
            return false
        }
        return true
    }

    override init() {
        super.init()
        synthesizer.delegate = self
    }

    func speakImmediately(_ text: String, rate: Float = 0.53) {
        onSpoken?(text)
        if UIAccessibility.isVoiceOverRunning {
            UIAccessibility.post(notification: .announcement, argument: text)
            return
        }
        if synthesizer.isSpeaking {
            synthesizer.stopSpeaking(at: .immediate)
        }
        speechStartTime = CACurrentMediaTime()
        // Rough conservative duration estimate (~12 chars/sec + 2.5s buffer) so state can never hang.
        expectedMaxDuration = max(3.5, Double(text.count) / 11.0 + 2.5)
        onSpeakingStateChanged?(true)
        synthesizer.speak(makeUtterance(text, rate: rate))
    }

    func process(snapshot: SpatialSnapshot, enabled: Bool) {
        guard enabled else { return }
        guard let alert = CueFormatter.automaticAlert(snapshot) else { return }

        let now = CACurrentMediaTime()

        if alert.urgent {
            let isNewUrgent = alert.text != lastAutoText
            let minGap: TimeInterval = isNewUrgent ? 1.4 : 2.8
            guard now - lastUrgentTime >= minGap else { return }
            lastUrgentTime = now
            lastAutoCueTime = now
            lastAutoText = alert.text
            speakImmediately(alert.text)
        } else {
            let sameMessage = alert.text == lastAutoText
            let minGap: TimeInterval = sameMessage ? 7.0 : 4.0
            guard now - lastAutoCueTime >= minGap else { return }
            guard !isCurrentlySpeaking else { return }

            lastAutoCueTime = now
            lastAutoText = alert.text
            speakImmediately(alert.text, rate: 0.53)
        }
    }

    func stopSpeaking() {
        if synthesizer.isSpeaking {
            synthesizer.stopSpeaking(at: .immediate)
        }
        expectedMaxDuration = 0
        onSpeakingStateChanged?(false)
    }

    nonisolated func speechSynthesizer(_ synthesizer: AVSpeechSynthesizer, didStart utterance: AVSpeechUtterance) {
        Task { @MainActor [weak self] in
            self?.onSpeakingStateChanged?(true)
        }
    }

    nonisolated func speechSynthesizer(_ synthesizer: AVSpeechSynthesizer, didFinish utterance: AVSpeechUtterance) {
        Task { @MainActor [weak self] in
            self?.expectedMaxDuration = 0
            self?.onSpeakingStateChanged?(false)
        }
    }

    nonisolated func speechSynthesizer(_ synthesizer: AVSpeechSynthesizer, didCancel utterance: AVSpeechUtterance) {
        Task { @MainActor [weak self] in
            if !synthesizer.isSpeaking {
                self?.expectedMaxDuration = 0
                self?.onSpeakingStateChanged?(false)
            }
        }
    }

    private func makeUtterance(_ text: String, rate: Float) -> AVSpeechUtterance {
        let utterance = AVSpeechUtterance(string: text)
        utterance.voice = AVSpeechSynthesisVoice(language: Locale.current.identifier)
            ?? AVSpeechSynthesisVoice(language: "en-US")
        utterance.rate = rate
        utterance.pitchMultiplier = 1.0
        utterance.volume = 1.0
        return utterance
    }
}
