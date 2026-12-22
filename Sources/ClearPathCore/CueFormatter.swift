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

    public static func describedObject(_ reading: SectorReading) -> String {
        if reading.surfaceKind == .person || reading.hardness == .person {
            return "person"
        }
        let noun = reading.surfaceKind.spokenNoun
        switch reading.hardness {
        case .soft:
            return "soft \(noun)"
        case .hard:
            return reading.surfaceKind == .unknown ? "hard object" : noun
        case .person:
            return "person"
        case .unknown:
            return noun
        }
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
            let label = describedObject(center)
            parts.append("\(label.prefix(1).uppercased() + label.dropFirst()) ahead at \(formattedMeters(center.distanceMeters)).")
        }

        // Explicitly announce a nearby person if not already the center object.
        if let person = snapshot.nearestPerson,
           person.distanceMeters <= 3.0,
           center.surfaceKind != .person {
            parts.append("Person \(directionPhrase(azimuthRadians: person.azimuthRadians)) at \(formattedMeters(person.distanceMeters)).")
        }

        // Mention closest side obstacle if within caution range.
        let left = snapshot.sectors[Sector.left.rawValue]
        let right = snapshot.sectors[Sector.right.rawValue]
        if left.proximity >= .caution && left.distanceMeters <= right.distanceMeters && left.surfaceKind != .person {
            let label = describedObject(left)
            parts.append("\(label.prefix(1).uppercased() + label.dropFirst()) on your left at \(formattedMeters(left.distanceMeters)).")
        } else if right.proximity >= .caution && right.surfaceKind != .person {
            let label = describedObject(right)
            parts.append("\(label.prefix(1).uppercased() + label.dropFirst()) on your right at \(formattedMeters(right.distanceMeters)).")
        }

        if center.proximity >= .caution,
           let openAz = snapshot.clearestHeadingAzimuthRadians,
           snapshot.clearestHeadingDistanceMeters > center.distanceMeters + 0.55 {
            parts.append("Open path \(directionPhrase(azimuthRadians: openAz)).")
        }

        return parts.joined(separator: " ")
    }

    /// Automatic high-priority callout when voice mode is enabled.
    /// Kept intentionally quiet for indoor spaces: only alerts on real hazards or very close stops.
    public static func automaticAlert(_ snapshot: SpatialSnapshot) -> (text: String, urgent: Bool)? {
        guard snapshot.trackingGood else { return nil }

        if snapshot.dropOff == .confirmed {
            return ("Careful, drop-off ahead.", true)
        }

        let center = snapshot.sectors[Sector.center.rawValue]
        if center.proximity == .stop {
            let label = describedObject(center)
            let capLabel = label.prefix(1).uppercased() + label.dropFirst()
            if let openAz = snapshot.clearestHeadingAzimuthRadians,
               snapshot.clearestHeadingDistanceMeters >= 1.5,
               abs(openAz) > 10.0 * .pi / 180.0 {
                return ("Stop. \(capLabel) ahead. Clear \(directionPhrase(azimuthRadians: openAz)).", true)
            }
            return ("Stop. \(capLabel) ahead.", true)
        }

        // Calmly notify about a person directly ahead within ~1.6m.
        if center.surfaceKind == .person && center.distanceMeters <= 1.6 {
            return ("Person ahead.", false)
        }

        if snapshot.stepUpDetected {
            return ("Step ahead.", false)
        }

        return nil
    }
}
