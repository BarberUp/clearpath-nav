import AVFoundation
import ClearPathCore
import Foundation
import QuartzCore
import UIKit

/// Calm, debounced voice assistant that plays nicely with iOS VoiceOver.
@MainActor
final class VoiceGuide {
    private let synthesizer = AVSpeechSynthesizer()
    private var lastAutoCueTime: TimeInterval = 0
    private var lastAutoText: String = ""
    private var lastUrgentTime: TimeInterval = 0

    var onSpoken: ((String) -> Void)?

    func speakImmediately(_ text: String) {
        onSpoken?(text)
        if UIAccessibility.isVoiceOverRunning {
            UIAccessibility.post(notification: .announcement, argument: text)
            return
        }
        if synthesizer.isSpeaking {
            synthesizer.stopSpeaking(at: .immediate)
        }
        let utterance = makeUtterance(text, rate: 0.54)
        synthesizer.speak(utterance)
    }

    func process(snapshot: SpatialSnapshot, enabled: Bool) {
        guard enabled else { return }
        guard let alert = CueFormatter.automaticAlert(snapshot) else { return }

        let now = CACurrentMediaTime()

        if alert.urgent {
            let isNewUrgent = alert.text != lastAutoText
            let minGap: TimeInterval = isNewUrgent ? 1.2 : 2.6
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
                synthesizer.speak(makeUtterance(alert.text, rate: 0.53))
            }
        }
    }

    func stopSpeaking() {
        if synthesizer.isSpeaking {
            synthesizer.stopSpeaking(at: .immediate)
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
