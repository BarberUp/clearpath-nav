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

public enum SurfaceKind: String, Codable, Sendable {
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
        case .unknown: return "object"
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

public enum SurfaceHardness: String, Codable, CaseIterable, Identifiable, Sendable {
    case hard
    case soft
    case person
    case unknown

    public var id: String { rawValue }

    public var displayName: String {
        switch self {
        case .hard: return "Hard"
        case .soft: return "Soft"
        case .person: return "Person"
        case .unknown: return "Object"
        }
    }
}

public enum StairsState: Equatable, Sendable {
    case none
    case stairsAhead
    case stairsUpAhead
    case stairsDownAhead
}

public enum GlassHazard: Equatable, Sendable {
    case none
    case windowOrGlass
    case mirror
}

public struct VisualHazardHints: Sendable {
    public let seesStairs: Bool
    public let stairsConfidence: Float
    public let seesMirror: Bool
    public let seesGlassOrWindow: Bool

    public static let none = VisualHazardHints(
        seesStairs: false,
        stairsConfidence: 0,
        seesMirror: false,
        seesGlassOrWindow: false
    )

    public init(
        seesStairs: Bool,
        stairsConfidence: Float,
        seesMirror: Bool,
        seesGlassOrWindow: Bool
    ) {
        self.seesStairs = seesStairs
        self.stairsConfidence = stairsConfidence
        self.seesMirror = seesMirror
        self.seesGlassOrWindow = seesGlassOrWindow
    }
}

public struct ObjectIdentity: Sendable, Equatable {
    public let name: String
    public let materialDescriptor: String?
    public let hardness: SurfaceHardness
    public let isUserCorrected: Bool

    public init(
        name: String,
        materialDescriptor: String? = nil,
        hardness: SurfaceHardness,
        isUserCorrected: Bool = false
    ) {
        self.name = name
        self.materialDescriptor = materialDescriptor
        self.hardness = hardness
        self.isUserCorrected = isUserCorrected
    }
}

public struct ShapeDescriptor: Sendable, Equatable {
    public let heightMeters: Float
    public let widthMeters: Float
    public let sizeAdjective: String?

    public init(heightMeters: Float, widthMeters: Float) {
        self.heightMeters = heightMeters
        self.widthMeters = widthMeters

        if heightMeters >= 1.55 {
            self.sizeAdjective = "tall"
        } else if heightMeters > 0.12 && heightMeters <= 0.68 {
            self.sizeAdjective = "low"
        } else if widthMeters >= 1.15 {
            self.sizeAdjective = "wide"
        } else if widthMeters > 0.05 && widthMeters <= 0.35 {
            self.sizeAdjective = "narrow"
        } else {
            self.sizeAdjective = nil
        }
    }
}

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

public enum NavigationAudioMode: String, CaseIterable, Identifiable, Sendable {
    case tonalBeacon
    case verbal

    public var id: String { rawValue }

    public var displayName: String {
        switch self {
        case .tonalBeacon: return "Tonal Beacon"
        case .verbal: return "Verbal Nav"
        }
    }

    public func toggled() -> NavigationAudioMode {
        self == .tonalBeacon ? .verbal : .tonalBeacon
    }
}

public struct SavedPin: Identifiable, Codable, Equatable, Sendable {
    public let id: UUID
    public var name: String
    public var x: Float
    public var y: Float
    public var z: Float
    public var floor: Int

    public var positionXZ: SIMD2<Float> { SIMD2<Float>(x, z) }
    public var position: SIMD3<Float> { SIMD3<Float>(x, y, z) }

    public init(
        id: UUID = UUID(),
        name: String,
        position: SIMD3<Float>,
        floor: Int = 0
    ) {
        self.id = id
        self.name = name
        self.x = position.x
        self.y = position.y
        self.z = position.z
        self.floor = floor
    }
}

public enum UpcomingRouteStairs: Equatable, Sendable {
    case none
    case goingUp(distanceMeters: Float)
    case goingDown(distanceMeters: Float)
    case currentlyOnStairsUp
    case currentlyOnStairsDown
}

public struct WalkedNode: Codable, Equatable, Sendable {
    public let id: Int
    public var x: Float
    public var y: Float
    public var z: Float
    public var floor: Int
    public var isStairNode: Bool
    public var neighbors: [Int]

    public var position: SIMD3<Float> { SIMD3<Float>(x, y, z) }
    public var positionXZ: SIMD2<Float> { SIMD2<Float>(x, z) }

    public init(
        id: Int,
        position: SIMD3<Float>,
        floor: Int,
        isStairNode: Bool = false,
        neighbors: [Int] = []
    ) {
        self.id = id
        self.x = position.x
        self.y = position.y
        self.z = position.z
        self.floor = floor
        self.isStairNode = isStairNode
        self.neighbors = neighbors
    }
}

public struct ActiveNavigationState: Sendable {
    public let destination: SavedPin
    public let waypoints: [SIMD2<Float>]
    public let waypoints3D: [SIMD3<Float>]
    public let remainingDistanceMeters: Float
    /// Signed heading error in radians relative to user's forward direction:
    /// negative = target is to your LEFT, positive = target is to your RIGHT, 0 = dead ahead.
    public let headingErrorRadians: Float
    public let nextWaypoint: SIMD2<Float>
    public let isOnHeading: Bool
    public let upcomingStairs: UpcomingRouteStairs
    public let verbalInstruction: String
    public let hasArrived: Bool

    public init(
        destination: SavedPin,
        waypoints: [SIMD2<Float>],
        waypoints3D: [SIMD3<Float>] = [],
        remainingDistanceMeters: Float,
        headingErrorRadians: Float,
        nextWaypoint: SIMD2<Float>,
        isOnHeading: Bool,
        upcomingStairs: UpcomingRouteStairs = .none,
        verbalInstruction: String,
        hasArrived: Bool
    ) {
        self.destination = destination
        self.waypoints = waypoints
        self.waypoints3D = waypoints3D
        self.remainingDistanceMeters = remainingDistanceMeters
        self.headingErrorRadians = headingErrorRadians
        self.nextWaypoint = nextWaypoint
        self.isOnHeading = isOnHeading
        self.upcomingStairs = upcomingStairs
        self.verbalInstruction = verbalInstruction
        self.hasArrived = hasArrived
    }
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
    public var noticeDistanceMeters: Float = 2.60
    public var maxScanRangeMeters: Float = 4.50
    public var minScanRangeMeters: Float = 0.25

    public var minObstacleHeightAboveFloor: Float = 0.16
    public var maxObstacleHeightAboveFloor: Float = 2.05

    public var defaultCameraHeightMeters: Float = 1.18

    public var dropOffDepthBelowFloor: Float = -0.26
    public var dropOffCorridorHalfWidth: Float = 0.42
    public var dropOffMinForward: Float = 0.70
    public var dropOffMaxForward: Float = 2.10
    public var dropOffMinSamples: Int = 18
    public var dropOffMaxVisibleFloorSamples: Int = 6
    public var dropOffConfirmFrames: Int = 5

    public var stepUpMinHeight: Float = 0.12
    public var stepUpMaxHeight: Float = 0.34
    public var stepUpMinForward: Float = 0.45
    public var stepUpMaxForward: Float = 1.85
    public var stepUpMinSamples: Int = 8
    public var stepUpConfirmFrames: Int = 4

    public var stairsConfirmFrames: Int = 4

    public var minSamplesPerSector: Int = 4
    public var minSamplesPerPolarBin: Int = 2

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

    public var yawRadians: Float {
        atan2(horizontalForward.x, -horizontalForward.z)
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
    public let label: String
    public let qualitativeDescription: String
    public let isUserCorrected: Bool
    public let proximity: ProximityLevel
    public let sampleCount: Int
    public let representativeWorldPoint: SIMD3<Float>?

    public init(
        sector: Sector,
        distanceMeters: Float,
        azimuthRadians: Float,
        surfaceKind: SurfaceKind,
        hardness: SurfaceHardness = .unknown,
        label: String? = nil,
        qualitativeDescription: String? = nil,
        isUserCorrected: Bool = false,
        proximity: ProximityLevel,
        sampleCount: Int,
        representativeWorldPoint: SIMD3<Float>? = nil
    ) {
        self.sector = sector
        self.distanceMeters = distanceMeters
        self.azimuthRadians = azimuthRadians
        self.surfaceKind = surfaceKind
        self.hardness = hardness
        let resolvedLabel = label ?? surfaceKind.spokenNoun
        self.label = resolvedLabel
        self.qualitativeDescription = qualitativeDescription ?? resolvedLabel
        self.isUserCorrected = isUserCorrected
        self.proximity = proximity
        self.sampleCount = sampleCount
        self.representativeWorldPoint = representativeWorldPoint
    }
}

public struct SpatialSnapshot: Sendable {
    public let timestamp: TimeInterval
    public let userPositionXZ: SIMD2<Float>
    public let userForwardXZ: SIMD2<Float>
    public let userRightXZ: SIMD2<Float>
    public let userYawRadians: Float
    /// Live vertical altitude relative to where scanning started (in meters; positive = went upstairs).
    public let relativeAltitudeMeters: Float
    /// Discrete floor index (~2.4m per story) so upstairs and downstairs maps stay separated.
    public let floorLevel: Int
    public let stairsState: StairsState
    public let glassHazard: GlassHazard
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
    public let polarBinsMeters: [Float]
    public let trackingGood: Bool

    public static let empty = SpatialSnapshot(
        timestamp: 0,
        userPositionXZ: SIMD2<Float>(0, 0),
        userForwardXZ: SIMD2<Float>(0, -1),
        userRightXZ: SIMD2<Float>(1, 0),
        userYawRadians: 0,
        relativeAltitudeMeters: 0,
        floorLevel: 0,
        stairsState: .none,
        glassHazard: .none,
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
