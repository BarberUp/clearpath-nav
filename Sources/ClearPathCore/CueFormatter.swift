import Foundation

/// Converts spatial snapshots into clean qualitative spoken descriptions and calm alerts.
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
        reading.qualitativeDescription
    }

    private static func capitalizedSentence(_ phrase: String) -> String {
        guard let first = phrase.first else { return phrase }
        return first.uppercased() + phrase.dropFirst()
    }

    /// On-demand qualitative scene readout when the user taps the screen.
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

        if snapshot.stairsState == .stairsDownAhead {
            parts.append("Stairs going down ahead.")
        } else if snapshot.stairsState == .stairsUpAhead {
            parts.append("Stairs going up ahead.")
        } else if snapshot.stairsState == .stairsAhead {
            parts.append("Stairs ahead.")
        } else if snapshot.glassHazard == .mirror {
            parts.append("Mirror directly ahead.")
        } else if snapshot.glassHazard == .windowOrGlass {
            parts.append("Glass or window ahead.")
        } else if snapshot.dropOff == .confirmed {
            parts.append("Warning, drop-off directly ahead.")
        } else if snapshot.stepUpDetected {
            parts.append("Low step ahead.")
        }

        let center = snapshot.sectors[Sector.center.rawValue]
        if snapshot.stairsState == .none {
            if center.proximity == .clear {
                parts.append("Clear straight ahead for \(formattedMeters(center.distanceMeters)).")
            } else {
                parts.append("\(capitalizedSentence(center.qualitativeDescription)) ahead at \(formattedMeters(center.distanceMeters)).")
            }
        }

        if let person = snapshot.nearestPerson,
           person.distanceMeters <= 3.0,
           center.surfaceKind != .person {
            parts.append("Person \(directionPhrase(azimuthRadians: person.azimuthRadians)) at \(formattedMeters(person.distanceMeters)).")
        }

        let left = snapshot.sectors[Sector.left.rawValue]
        let right = snapshot.sectors[Sector.right.rawValue]
        if left.proximity >= .caution && left.distanceMeters <= right.distanceMeters && left.surfaceKind != .person {
            parts.append("\(capitalizedSentence(left.qualitativeDescription)) on your left at \(formattedMeters(left.distanceMeters)).")
        } else if right.proximity >= .caution && right.surfaceKind != .person {
            parts.append("\(capitalizedSentence(right.qualitativeDescription)) on your right at \(formattedMeters(right.distanceMeters)).")
        }

        if center.proximity >= .caution,
           snapshot.stairsState == .none,
           let openAz = snapshot.clearestHeadingAzimuthRadians,
           snapshot.clearestHeadingDistanceMeters > center.distanceMeters + 0.55 {
            parts.append("Open path \(directionPhrase(azimuthRadians: openAz)).")
        }

        return parts.joined(separator: " ")
    }

    public static func automaticAlert(_ snapshot: SpatialSnapshot) -> (text: String, urgent: Bool)? {
        guard snapshot.trackingGood else { return nil }

        if snapshot.stairsState == .stairsDownAhead {
            return ("Stairs going down ahead.", true)
        }
        if snapshot.stairsState == .stairsUpAhead {
            return ("Stairs going up ahead.", false)
        }
        if snapshot.stairsState == .stairsAhead {
            return ("Stairs ahead.", false)
        }
        if snapshot.glassHazard == .mirror {
            return ("Mirror ahead.", false)
        }
        if snapshot.glassHazard == .windowOrGlass {
            return ("Glass ahead.", false)
        }
        if snapshot.dropOff == .confirmed {
            return ("Careful, drop-off ahead.", true)
        }

        let center = snapshot.sectors[Sector.center.rawValue]
        if center.proximity == .stop {
            let label = capitalizedSentence(center.qualitativeDescription)
            if let openAz = snapshot.clearestHeadingAzimuthRadians,
               snapshot.clearestHeadingDistanceMeters >= 1.5,
               abs(openAz) > 10.0 * .pi / 180.0 {
                return ("Stop. \(label) ahead. Clear \(directionPhrase(azimuthRadians: openAz)).", true)
            }
            return ("Stop. \(label) ahead.", true)
        }

        if center.surfaceKind == .person && center.distanceMeters <= 1.6 {
            return ("Person ahead.", false)
        }

        if snapshot.stepUpDetected {
            return ("Step ahead.", false)
        }

        return nil
    }
}
