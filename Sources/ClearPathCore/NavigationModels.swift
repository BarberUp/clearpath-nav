import Foundation
import simd

/// Five forward angular sectors spanning -45° (left) to +45° (right).
public enum Sector: Int, CaseIterable, Sendable, Identifiable {
    case farLeft = 0
    case left = 1
    case center = 2
    case right = 3
    case farRight = 4

    public var id: Int { rawValue }

    /// Center azimuth in radians (negative = left, positive = right).
    public var centerAzimuthRadians: Float {
        switch self {
        case .farLeft: return -36.0 * .pi / 180.0
        case .left: return -18.0 * .pi / 180.0
        case .center: return 0.0
        case .right: return 18.0 * .pi / 180.0
        case .farRight: return 36.0 * .pi / 180.0
        }
    }

    public var spokenName: String {
        switch self {
        case .farLeft: return "far left"
        case .left: return "left"
        case .center: return "ahead"
        case .right: return "right"
        case .farRight: return "far right"
        }
    }

    public static func from(azimuthRadians: Float) -> Sector? {
        let deg = azimuthRadians * 180.0 / .pi
        switch deg {
        case -45.0 ..< -27.0: return .farLeft
        case -27.0 ..< -9.0: return .left
        case -9.0 ... 9.0: return .center
        case 9.0 ..< 27.0: return .right
        case 27.0 ... 45.0: return .farRight
        default: return nil
        }
    }
}

public enum ProximityLevel: Int, Comparable, Sendable {
    case clear = 0
    case notice = 1
    case caution = 2
    case stop = 3

    public static func < (lhs: ProximityLevel, rhs: ProximityLevel) -> Bool {
        lhs.rawValue < rhs.rawValue
    }
}

public enum SurfaceKind: String, Sendable {
    case unknown
    case person
    case wall
    case door
    case table
    case seat
    case floor
    case ceiling
    case window

    public var spokenNoun: String {
        switch self {
        case .unknown: return "obstacle"
        case .person: return "person"
        case .wall: return "wall"
        case .door: return "door"
        case .table: return "table"
        case .seat: return "chair"
        case .floor: return "floor"
        case .ceiling: return "ceiling"
        case .window: return "window"
        }
    }

    /// Default material hardness inferred from ARKit mesh classification before Vision refinement.
    public var defaultHardness: SurfaceHardness {
        switch self {
        case .person:
            return .person
        case .seat:
            return .soft
        case .wall, .door, .table, .window, .floor, .ceiling:
            return .hard
        case .unknown:
            return .unknown
        }
    }
}

/// Acoustic material category used to pick distinct 3D spatial sonar timbres.
public enum SurfaceHardness: String, Sendable {
    case hard
    case soft
    case person
    case unknown

    public var displayName: String {
        switch self {
        case .hard: return "Hard"
        case .soft: return "Soft"
        case .person: return "Person"
        case .unknown: return "Object"
        }
    }
}

/// A person detected via Apple Vision and localized in 3D via LiDAR depth.
public struct DetectedPerson: Sendable {
    public let worldPosition: SIMD3<Float>
    public let distanceMeters: Float
    public let azimuthRadians: Float
    public let confidence: Float

    public init(
        worldPosition: SIMD3<Float>,
        distanceMeters: Float,
        azimuthRadians: Float,
        confidence: Float
    ) {
        self.worldPosition = worldPosition
        self.distanceMeters = distanceMeters
        self.azimuthRadians = azimuthRadians
        self.confidence = confidence
    }
}

public enum DropOffAlert: Int, Comparable, Sendable {
    case none = 0
    case possible = 1
    case confirmed = 2

    public static func < (lhs: DropOffAlert, rhs: DropOffAlert) -> Bool {
        lhs.rawValue < rhs.rawValue
    }
}

public enum TiltStatus: Equatable, Sendable {
    case good
    case tooHigh
    case tooLow
}

public enum FeedbackMode: String, CaseIterable, Identifiable, Sendable {
    case sonarOnly
    case sonarAndHaptics
    case full
    case quietHaptics
    case voiceOnly

    public var id: String { rawValue }

    public var displayName: String {
        switch self {
        case .sonarOnly: return "Sonar Only"
        case .sonarAndHaptics: return "Sonar & Haptics"
        case .full: return "Sonar, Haptics & Voice"
        case .quietHaptics: return "Haptics Only"
        case .voiceOnly: return "Voice Assistant"
        }
    }

    public var sonarEnabled: Bool {
        self == .sonarOnly || self == .sonarAndHaptics || self == .full
    }

    public var hapticsEnabled: Bool {
        self == .sonarAndHaptics || self == .full || self == .quietHaptics
    }

    public var voiceEnabled: Bool {
        self == .full || self == .voiceOnly
    }

    public func next() -> FeedbackMode {
        let all = Self.allCases
        guard let idx = all.firstIndex(of: self) else { return .sonarOnly }
        return all[(idx + 1) % all.count]
    }

    public func previous() -> FeedbackMode {
        let all = Self.allCases
        guard let idx = all.firstIndex(of: self) else { return .sonarOnly }
        return all[(idx - 1 + all.count) % all.count]
    }
}

public struct CorridorConfig: Sendable {
    public var stopDistanceMeters: Float = 0.70
    public var cautionDistanceMeters: Float = 1.35
    public var noticeDistanceMeters: Float = 2.40
    public var maxScanRangeMeters: Float = 4.50
    public var minScanRangeMeters: Float = 0.25

    /// Vertical slice above the floor considered a body-corridor obstacle.
    public var minObstacleHeightAboveFloor: Float = 0.16
    public var maxObstacleHeightAboveFloor: Float = 2.05

    /// Fallback camera height above the floor before a floor plane is detected.
    public var defaultCameraHeightMeters: Float = 1.15

    /// Drop-off detection corridor parameters.
    public var dropOffDepthBelowFloor: Float = -0.18
    public var dropOffCorridorHalfWidth: Float = 0.42
    public var dropOffMinForward: Float = 0.65
    public var dropOffMaxForward: Float = 2.25
    public var dropOffMinSamples: Int = 6
    public var dropOffConfirmFrames: Int = 3

    /// Low step / threshold / bottom-stair detection band.
    public var stepUpMinHeight: Float = 0.11
    public var stepUpMaxHeight: Float = 0.34
    public var stepUpMinForward: Float = 0.45
    public var stepUpMaxForward: Float = 1.90
    public var stepUpMinSamples: Int = 5
    public var stepUpConfirmFrames: Int = 3

    /// Minimum obstacle samples in a sector/bin to suppress single-pixel noise.
    public var minSamplesPerSector: Int = 4
    public var minSamplesPerPolarBin: Int = 2

    /// Pitch guardrails in degrees (0° = level horizon, negative = tilted down).
    public var minPitchDegrees: Float = -52.0
    public var maxPitchDegrees: Float = 16.0

    public init() {}

    public func proximity(for distanceMeters: Float) -> ProximityLevel {
        if distanceMeters < stopDistanceMeters {
            return .stop
        } else if distanceMeters < cautionDistanceMeters {
            return .caution
        } else if distanceMeters < noticeDistanceMeters {
            return .notice
        } else {
            return .clear
        }
    }
}

public struct CameraHeadingBasis: Sendable {
    public let position: SIMD3<Float>
    public let horizontalForward: SIMD3<Float>
    public let horizontalRight: SIMD3<Float>
    public let pitchRadians: Float

    public var pitchDegrees: Float {
        pitchRadians * 180.0 / .pi
    }

    public init(
        position: SIMD3<Float>,
        horizontalForward: SIMD3<Float>,
        horizontalRight: SIMD3<Float>,
        pitchRadians: Float
    ) {
        self.position = position
        self.horizontalForward = horizontalForward
        self.horizontalRight = horizontalRight
        self.pitchRadians = pitchRadians
    }
}

public struct SectorReading: Sendable, Identifiable {
    public var id: Int { sector.rawValue }
    public let sector: Sector
    public let distanceMeters: Float
    public let azimuthRadians: Float
    public let surfaceKind: SurfaceKind
    public let hardness: SurfaceHardness
    public let proximity: ProximityLevel
    public let sampleCount: Int
    public let representativeWorldPoint: SIMD3<Float>?

    public init(
        sector: Sector,
        distanceMeters: Float,
        azimuthRadians: Float,
        surfaceKind: SurfaceKind,
        hardness: SurfaceHardness = .unknown,
        proximity: ProximityLevel,
        sampleCount: Int,
        representativeWorldPoint: SIMD3<Float>? = nil
    ) {
        self.sector = sector
        self.distanceMeters = distanceMeters
        self.azimuthRadians = azimuthRadians
        self.surfaceKind = surfaceKind
        self.hardness = hardness
        self.proximity = proximity
        self.sampleCount = sampleCount
        self.representativeWorldPoint = representativeWorldPoint
    }
}

public struct SpatialSnapshot: Sendable {
    public let timestamp: TimeInterval
    public let sectors: [SectorReading]
    public let centerDistanceMeters: Float
    public let nearestDistanceMeters: Float
    public let nearestAzimuthRadians: Float
    public let nearestSector: Sector
    public let nearestSurface: SurfaceKind
    public let nearestHardness: SurfaceHardness
    public let nearestProximity: ProximityLevel
    public let nearestPerson: DetectedPerson?
    public let clearestHeadingAzimuthRadians: Float?
    public let clearestHeadingDistanceMeters: Float
    public let dropOff: DropOffAlert
    public let stepUpDetected: Bool
    public let tiltStatus: TiltStatus
    public let pitchDegrees: Float
    public let estimatedFloorY: Float?
    /// 19 angular bins from -45° to +45° (5° per bin), each holding clearance in meters.
    public let polarBinsMeters: [Float]
    public let trackingGood: Bool

    public static let empty = SpatialSnapshot(
        timestamp: 0,
        sectors: Sector.allCases.map {
            SectorReading(
                sector: $0,
                distanceMeters: 4.5,
                azimuthRadians: $0.centerAzimuthRadians,
                surfaceKind: .unknown,
                hardness: .unknown,
                proximity: .clear,
                sampleCount: 0,
                representativeWorldPoint: nil
            )
        },
        centerDistanceMeters: 4.5,
        nearestDistanceMeters: 4.5,
        nearestAzimuthRadians: 0,
        nearestSector: .center,
        nearestSurface: .unknown,
        nearestHardness: .unknown,
        nearestProximity: .clear,
        nearestPerson: nil,
        clearestHeadingAzimuthRadians: 0,
        clearestHeadingDistanceMeters: 4.5,
        dropOff: .none,
        stepUpDetected: false,
        tiltStatus: .good,
        pitchDegrees: -15,
        estimatedFloorY: nil,
        polarBinsMeters: Array(repeating: 4.5, count: 19),
        trackingGood: false
    )
}
