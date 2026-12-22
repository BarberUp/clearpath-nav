import Foundation

/// Converts spatial snapshots into short, calm, non-repetitive spoken guidance.
public enum CueFormatter {
    public static func directionPhrase(azimuthRadians: Float) -> String {
        let deg = azimuthRadians * 180.0 / .pi
        switch deg {
        case ..<(-26.0): return "hard left"
        case -26.0 ..< -10.0: return "to your left"
        case -10.0 ... 10.0: return "straight ahead"
        case 10.0 ..< 26.0: return "to your right"
        default: return "hard right"
        }
    }

    public static func formattedMeters(_ meters: Float) -> String {
        if meters >= 4.0 {
            return "over 4 meters"
        }
        let rounded = (meters * 10).rounded() / 10
        if rounded == 1.0 {
            return "1 meter"
        }
        return String(format: "%.1f meters", rounded)
    }

    /// On-demand scene readout when the user taps the screen.
    public static func describeScene(_ snapshot: SpatialSnapshot) -> String {
        if !snapshot.trackingGood {
            return "Tracking is warming up. Move the phone slowly."
        }

        if snapshot.tiltStatus == .tooHigh {
            return "Phone is aimed too high. Tilt slightly down."
        }
        if snapshot.tiltStatus == .tooLow {
            return "Phone is aimed too low. Tilt up slightly."
        }

        var parts: [String] = []

        if snapshot.dropOff == .confirmed {
            parts.append("Warning, drop-off directly ahead.")
        } else if snapshot.stepUpDetected {
            parts.append("Low step ahead.")
        }

        let center = snapshot.sectors[Sector.center.rawValue]
        if center.proximity == .clear {
            parts.append("Clear straight ahead for \(formattedMeters(center.distanceMeters)).")
        } else {
            let noun = center.surfaceKind.spokenNoun.capitalized
            parts.append("\(noun) ahead at \(formattedMeters(center.distanceMeters)).")
        }

        // Mention closest side obstacle if within caution range.
        let left = snapshot.sectors[Sector.left.rawValue]
        let right = snapshot.sectors[Sector.right.rawValue]
        if left.proximity >= .caution && left.distanceMeters <= right.distanceMeters {
            parts.append("\(left.surfaceKind.spokenNoun.capitalized) on your left at \(formattedMeters(left.distanceMeters)).")
        } else if right.proximity >= .caution {
            parts.append("\(right.surfaceKind.spokenNoun.capitalized) on your right at \(formattedMeters(right.distanceMeters)).")
        }

        // Suggest clearest heading if straight ahead is blocked.
        if center.proximity >= .caution,
           let openAz = snapshot.clearestHeadingAzimuthRadians,
           snapshot.clearestHeadingDistanceMeters > center.distanceMeters + 0.55 {
            parts.append("Open path \(directionPhrase(azimuthRadians: openAz)).")
        }

        return parts.joined(separator: " ")
    }

    /// Automatic high-priority callout for hazards or blocked center path.
    public static func automaticAlert(_ snapshot: SpatialSnapshot) -> (text: String, urgent: Bool)? {
        guard snapshot.trackingGood else { return nil }

        if snapshot.dropOff == .confirmed {
            return ("Careful, drop-off ahead.", true)
        }

        let center = snapshot.sectors[Sector.center.rawValue]
        if center.proximity == .stop {
            let noun = center.surfaceKind.spokenNoun
            if let openAz = snapshot.clearestHeadingAzimuthRadians,
               snapshot.clearestHeadingDistanceMeters >= 1.5,
               abs(openAz) > 10.0 * .pi / 180.0 {
                return ("Stop. \(noun.capitalized) ahead. Clear \(directionPhrase(azimuthRadians: openAz)).", true)
            }
            return ("Stop. \(noun.capitalized) ahead.", true)
        }

        if snapshot.stepUpDetected {
            return ("Step ahead.", false)
        }

        if center.proximity == .caution {
            let noun = center.surfaceKind.spokenNoun
            if let openAz = snapshot.clearestHeadingAzimuthRadians,
               snapshot.clearestHeadingDistanceMeters > center.distanceMeters + 0.7,
               abs(openAz) > 10.0 * .pi / 180.0 {
                return ("\(noun.capitalized) ahead, open \(directionPhrase(azimuthRadians: openAz)).", false)
            }
            return ("\(noun.capitalized) ahead.", false)
        }

        if snapshot.tiltStatus == .tooHigh {
            return ("Tilt phone slightly down.", false)
        }
        if snapshot.tiltStatus == .tooLow {
            return ("Tilt phone up slightly.", false)
        }

        return nil
    }
}
