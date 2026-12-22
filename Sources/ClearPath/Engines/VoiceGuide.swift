import AVFoundation
import ClearPathCore
import Foundation
import QuartzCore
import UIKit

/// Calm, debounced voice assistant that plays nicely with iOS VoiceOver
/// and notifies the audio engine so continuous sonar ducks cleanly during speech.
@MainActor
final class VoiceGuide: NSObject, AVSpeechSynthesizerDelegate {
    private let synthesizer = AVSpeechSynthesizer()
    private var lastAutoCueTime: TimeInterval = 0
    private var lastAutoText: String = ""
    private var lastUrgentTime: TimeInterval = 0

    var onSpoken: ((String) -> Void)?
    var onSpeakingStateChanged: ((Bool) -> Void)?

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
        onSpeakingStateChanged?(true)
        let utterance = makeUtterance(text, rate: rate)
        synthesizer.speak(utterance)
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
            guard !synthesizer.isSpeaking else { return }

            lastAutoCueTime = now
            lastAutoText = alert.text
            onSpoken?(alert.text)

            if UIAccessibility.isVoiceOverRunning {
                UIAccessibility.post(notification: .announcement, argument: alert.text)
            } else {
                onSpeakingStateChanged?(true)
                synthesizer.speak(makeUtterance(alert.text, rate: 0.53))
            }
        }
    }

    func stopSpeaking() {
        if synthesizer.isSpeaking {
            synthesizer.stopSpeaking(at: .immediate)
        }
        onSpeakingStateChanged?(false)
    }

    nonisolated func speechSynthesizer(_ synthesizer: AVSpeechSynthesizer, didStart utterance: AVSpeechUtterance) {
        Task { @MainActor [weak self] in
            self?.onSpeakingStateChanged?(true)
        }
    }

    nonisolated func speechSynthesizer(_ synthesizer: AVSpeechSynthesizer, didFinish utterance: AVSpeechUtterance) {
        Task { @MainActor [weak self] in
            self?.onSpeakingStateChanged?(false)
        }
    }

    nonisolated func speechSynthesizer(_ synthesizer: AVSpeechSynthesizer, didCancel utterance: AVSpeechUtterance) {
        Task { @MainActor [weak self] in
            self?.onSpeakingStateChanged?(false)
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
