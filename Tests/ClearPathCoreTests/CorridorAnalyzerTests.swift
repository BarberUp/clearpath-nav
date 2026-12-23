import ClearPathCore
import simd
import XCTest

final class CorridorAnalyzerTests: XCTestCase {
    private func makeLevelBasis(
        position: SIMD3<Float> = SIMD3<Float>(0, 1.25, 0),
        forward: SIMD3<Float> = SIMD3<Float>(0, 0, -1),
        right: SIMD3<Float> = SIMD3<Float>(1, 0, 0)
    ) -> CameraHeadingBasis {
        CameraHeadingBasis(
            position: position,
            horizontalForward: forward,
            horizontalRight: right,
            pitchRadians: -15.0 * .pi / 180.0
        )
    }

    func testFloorPointsAreRejectedAndTabletopDoesNotTriggerFalseDropOff() {
        let analyzer = CorridorAnalyzer()
        analyzer.updateFloorPlaneY(0.0, isExplicitFloor: true, cameraY: 1.30)
        analyzer.updateFloorPlaneY(0.65, isExplicitFloor: false, cameraY: 1.30)

        let basis = makeLevelBasis(position: SIMD3<Float>(0, 1.30, 0))
        var floorPoints: [SIMD3<Float>] = []
        for z in stride(from: Float(-0.6), through: Float(-3.2), by: -0.1) {
            for x in stride(from: Float(-0.9), through: Float(0.9), by: 0.1) {
                floorPoints.append(SIMD3<Float>(x, 0.01, z))
            }
        }

        for i in 0 ..< 6 {
            let snap = analyzer.analyze(worldPoints: floorPoints, basis: basis, timestamp: Double(i) * 0.1)
            XCTAssertEqual(snap.nearestProximity, .clear)
            XCTAssertEqual(snap.dropOff, .none)
            XCTAssertEqual(snap.stairsState, .none)
        }
    }

    func testStairsGoingUpDetectedAcrossDepthSlicesAndTracksAltitude() {
        let analyzer = CorridorAnalyzer()
        analyzer.updateFloorPlaneY(0.0, isExplicitFloor: true, cameraY: 1.25)
        let basis = makeLevelBasis(position: SIMD3<Float>(0, 1.25, 0))

        // Simulate a rising staircase from z = -0.6m to -2.2m (slope ~0.6m rise per 1m forward).
        var stairPoints: [SIMD3<Float>] = []
        for step in 0 ..< 6 {
            let z = -(0.65 + Float(step) * 0.30)
            let y = 0.08 + Float(step) * 0.18
            for x in stride(from: Float(-0.35), through: Float(0.35), by: 0.1) {
                stairPoints.append(SIMD3<Float>(x, y, z))
            }
        }

        var snap = SpatialSnapshot.empty
        for i in 1 ... 4 {
            snap = analyzer.analyze(worldPoints: stairPoints, basis: basis, timestamp: Double(i) * 0.1)
        }
        XCTAssertEqual(snap.stairsState, .stairsUpAhead)

        // Simulate walking upstairs (+2.5m vertical climb) -> altitude & floorLevel should update!
        let upstairsBasis = makeLevelBasis(position: SIMD3<Float>(0, 3.75, -3.0))
        let upstairsSnap = analyzer.analyze(worldPoints: [], basis: upstairsBasis, timestamp: 5.0)
        XCTAssertEqual(upstairsSnap.relativeAltitudeMeters, 2.5, accuracy: 0.05)
        XCTAssertEqual(upstairsSnap.floorLevel, 1)
    }

    func testStairsGoingDownDetectedAcrossDepthSlices() {
        let analyzer = CorridorAnalyzer()
        analyzer.updateFloorPlaneY(0.0, isExplicitFloor: true, cameraY: 1.25)
        let basis = makeLevelBasis(position: SIMD3<Float>(0, 1.25, 0))

        var stairPoints: [SIMD3<Float>] = []
        for step in 0 ..< 6 {
            let z = -(0.65 + Float(step) * 0.30)
            let y = -(0.12 + Float(step) * 0.18)
            for x in stride(from: Float(-0.35), through: Float(0.35), by: 0.1) {
                stairPoints.append(SIMD3<Float>(x, y, z))
            }
        }

        var snap = SpatialSnapshot.empty
        for i in 1 ... 4 {
            snap = analyzer.analyze(worldPoints: stairPoints, basis: basis, timestamp: Double(i) * 0.1)
        }
        XCTAssertEqual(snap.stairsState, .stairsDownAhead)
        XCTAssertEqual(snap.dropOff, .confirmed)
    }

    func testHeadingUpMapProjectionMapsForwardToUpAndRightToRight() {
        // User turned 90° right -> facing +X (forward = (1, 0), right = (0, 1))
        let user = SIMD2<Float>(0, 0)
        let forward = SIMD2<Float>(1, 0)
        let right = SIMD2<Float>(0, 1)

        // Wall 2m straight ahead at (+2, 0) -> must project to (screenRight: 0, screenDown: -2) (STRAIGHT UP!)
        let aheadProj = EnvironmentMapStore.projectWorldToHeadingUp(
            worldXZ: SIMD2<Float>(2, 0),
            userXZ: user,
            forwardXZ: forward,
            rightXZ: right
        )
        XCTAssertEqual(aheadProj.x, 0, accuracy: 0.001)
        XCTAssertEqual(aheadProj.y, -2, accuracy: 0.001)

        // Wall 2m to user's right at (0, +2) -> must project to (+2, 0) (STRAIGHT RIGHT!)
        let rightProj = EnvironmentMapStore.projectWorldToHeadingUp(
            worldXZ: SIMD2<Float>(0, 2),
            userXZ: user,
            forwardXZ: forward,
            rightXZ: right
        )
        XCTAssertEqual(rightProj.x, 2, accuracy: 0.001)
        XCTAssertEqual(rightProj.y, 0, accuracy: 0.001)
    }

    func testLogOddsMapRayCarvingErasesStaleWallsAndExcludesPeople() {
        let store = EnvironmentMapStore(cellSize: 0.16)
        let basis = makeLevelBasis(position: SIMD3<Float>(0, 1.25, 0))

        // 1. Place a fake wall at (0, 1.0, -1.0)
        let fakeWall = SIMD3<Float>(0.0, 1.0, -1.0)
        store.ingestFrame(worldPoints: [fakeWall], basis: basis, floorY: 0.0) { _ in .hard }
        XCTAssertFalse(store.renderSnapshot().occupiedCells.isEmpty)

        // 2. Now LiDAR sees straight past it to a real wall at (0, 1.0, -2.5) for several frames -> ray-carving erases the fake wall!
        let realWall = SIMD3<Float>(0.0, 1.0, -2.5)
        for _ in 0 ..< 5 {
            store.ingestFrame(worldPoints: [realWall], basis: basis, floorY: 0.0) { _ in .hard }
        }
        let fakeWallCells = store.renderSnapshot().occupiedCells.filter { cell in
            let wz = (Float(cell.key.gz) + 0.5) * store.cellSize
            return abs(wz - (-1.0)) < 0.25
        }
        XCTAssertTrue(fakeWallCells.isEmpty, "Ray-carving should erase stale walls when LiDAR sees past them")

        // 3. Points near a detected person must NEVER be baked into the map as walls!
        store.reset()
        let person = DetectedPerson(
            worldPosition: SIMD3<Float>(0.0, 1.1, -1.5),
            distanceMeters: 1.5,
            azimuthRadians: 0.0,
            confidence: 0.95
        )
        let personPoints = [
            SIMD3<Float>(0.0, 1.0, -1.5),
            SIMD3<Float>(0.1, 1.2, -1.45),
            SIMD3<Float>(-0.1, 0.9, -1.55)
        ]
        for _ in 0 ..< 4 {
            store.ingestFrame(worldPoints: personPoints, basis: basis, floorY: 0.0, detectedPeople: [person]) { _ in .hard }
        }
        XCTAssertTrue(store.renderSnapshot().occupiedCells.isEmpty, "People must be excluded from static map walls")
    }

    func testQualitativeDescriptionsNeverProduceWeirdPeopleAdjectives() {
        let narrowShape = ShapeDescriptor(heightMeters: 1.2, widthMeters: 0.25)
        let weirdPerson = ObjectIdentity(name: "people", materialDescriptor: "furry", hardness: .person)
        XCTAssertEqual(CorridorAnalyzer.composeQualitativeDescription(identity: weirdPerson, shape: narrowShape), "person")

        let lowCouch = ShapeDescriptor(heightMeters: 0.55, widthMeters: 1.4)
        let couchId = ObjectIdentity(name: "couch", materialDescriptor: "fabric", hardness: .soft)
        XCTAssertEqual(CorridorAnalyzer.composeQualitativeDescription(identity: couchId, shape: lowCouch), "low fabric couch")

        // Incompatible material (e.g. tiled couch) should be stripped automatically
        let badCouch = ObjectIdentity(name: "couch", materialDescriptor: "tiled", hardness: .soft)
        XCTAssertEqual(CorridorAnalyzer.composeQualitativeDescription(identity: badCouch, shape: lowCouch), "low couch")
    }

    func testUserCorrectionsPersistAndOverrideAutoDetection() {
        let store = EnvironmentMapStore(cellSize: 0.16)
        let couchPoint = SIMD3<Float>(0.5, 0.6, -1.5)
        store.recordUserCorrection(at: couchPoint, floorLevel: 0, name: "blue loveseat", materialDescriptor: "fabric", hardness: .soft)
        store.upsertAutoObject(at: couchPoint, floorLevel: 0, identity: ObjectIdentity(name: "chair", hardness: .hard))

        let recalled = store.lookupObject(near: SIMD3<Float>(0.6, 0.5, -1.4))
        XCTAssertEqual(recalled?.name, "blue loveseat")
        XCTAssertEqual(recalled?.isUserCorrected, true)
    }

    func testOnDeviceMirrorGlassAndVisionStairsFusion() {
        let analyzer = CorridorAnalyzer()
        analyzer.updateFloorPlaneY(0.0, isExplicitFloor: true, cameraY: 1.25)
        let basis = makeLevelBasis(position: SIMD3<Float>(0, 1.25, 0))

        // Mirror detected via on-device Vision hints -> confirms after 3 frames.
        let mirrorHint = VisualHazardHints(seesStairs: false, stairsConfidence: 0, seesMirror: true, seesGlassOrWindow: false)
        var snap = SpatialSnapshot.empty
        for i in 1 ... 3 {
            snap = analyzer.analyze(worldPoints: [], basis: basis, timestamp: Double(i) * 0.1, visualHazards: mirrorHint)
        }
        XCTAssertEqual(snap.glassHazard, .mirror)

        // Vision sees stairs ahead from farther away (before LiDAR sees slope) -> confirms .stairsAhead.
        let stairsHint = VisualHazardHints(seesStairs: true, stairsConfidence: 0.55, seesMirror: false, seesGlassOrWindow: false)
        for i in 4 ... 6 {
            snap = analyzer.analyze(worldPoints: [], basis: basis, timestamp: Double(i) * 0.1, visualHazards: stairsHint)
        }
        XCTAssertEqual(snap.stairsState, .stairsAhead)
    }

    func testIndoorAStarRoutesAroundWallThroughDoorwayAndComputesHeadingError() {
        let cellSize: Float = 0.20
        // Build a wall across z = -1.0m from x = -2.0m to +2.0m, leaving a doorway gap at x = +1.0m..+1.6m.
        var occupied = Set<MapCellKey>()
        for gx in -10 ... 10 {
            if gx >= 5 && gx <= 8 { continue } // Doorway opening
            occupied.insert(MapCellKey(gx: gx, gz: -5, floor: 0))
        }
        let grid = PathfindingGrid(cellSize: cellSize, occupiedCells: occupied, floor: 0)
        let kitchenPin = SavedPin(name: "Kitchen", position: SIMD3<Float>(0.0, 0.0, -2.0), floor: 0)

        // Start at (0, 0) facing straight North (0, -1); must route RIGHT toward the doorway!
        let nav = IndoorPathfinder.planRoute(
            from: SIMD2<Float>(0, 0),
            userForwardXZ: SIMD2<Float>(0, -1),
            userRightXZ: SIMD2<Float>(1, 0),
            to: kitchenPin,
            grid: grid
        )

        XCTAssertFalse(nav.hasArrived)
        XCTAssertGreaterThan(nav.waypoints.count, 2, "Path should bend around the wall through the doorway")
        XCTAssertGreaterThan(nav.headingErrorRadians, 0.1, "First waypoint toward right-side doorway should be to user's RIGHT (+radians)")
        XCTAssertFalse(nav.isOnHeading)

        // Standing within 0.5m of the pin triggers arrival!
        let arrivedNav = IndoorPathfinder.planRoute(
            from: SIMD2<Float>(0.0, -1.6),
            userForwardXZ: SIMD2<Float>(0, -1),
            userRightXZ: SIMD2<Float>(1, 0),
            to: kitchenPin,
            grid: grid
        )
        XCTAssertTrue(arrivedNav.hasArrived)
        XCTAssertTrue(arrivedNav.isOnHeading)
    }

    func testPortraitSceneKitCameraTransformMatchesPhoneRightUpForward() {
        // ARKit landscape-right transform for an upright portrait iPhone facing -Z:
        // cam +X -> world -Y (down), cam +Y -> world +X (right), cam +Z -> world +Z (back)
        let arkitTransform = simd_float4x4(columns: (
            SIMD4<Float>(0, -1, 0, 0),
            SIMD4<Float>(1, 0, 0, 0),
            SIMD4<Float>(0, 0, 1, 0),
            SIMD4<Float>(1.5, 1.2, -2.0, 1)
        ))

        let scnTransform = IndoorPathfinder.portraitSceneKitCameraTransform(from: arkitTransform)
        // SceneKit portrait +X must point world +X (Right), +Y must point world +Y (Up), -Z must point world -Z (Forward)
        let right = scnTransform * SIMD4<Float>(1, 0, 0, 0)
        let up = scnTransform * SIMD4<Float>(0, 1, 0, 0)
        let forward = scnTransform * SIMD4<Float>(0, 0, -1, 0)
        XCTAssertEqual(right.x, 1, accuracy: 0.001)
        XCTAssertEqual(up.y, 1, accuracy: 0.001)
        XCTAssertEqual(forward.z, -1, accuracy: 0.001)
    }

    func testVerbalNavigationAnnouncesStairsAndSignificantHazardsAlongRoute() {
        let analyzer = CorridorAnalyzer()
        analyzer.updateFloorPlaneY(0.0, isExplicitFloor: true, cameraY: 1.25)
        let basis = makeLevelBasis(position: SIMD3<Float>(0, 1.25, 0))

        // Build descending stairs ahead
        var stairPoints: [SIMD3<Float>] = []
        for step in 0 ..< 6 {
            let z = -(0.65 + Float(step) * 0.30)
            let y = -(0.12 + Float(step) * 0.18)
            for x in stride(from: Float(-0.35), through: Float(0.35), by: 0.1) {
                stairPoints.append(SIMD3<Float>(x, y, z))
            }
        }
        var snap = SpatialSnapshot.empty
        for i in 1 ... 4 {
            snap = analyzer.analyze(worldPoints: stairPoints, basis: basis, timestamp: Double(i) * 0.1)
        }

        let grid = PathfindingGrid(cellSize: 0.16, occupiedCells: [], floor: 0)
        let pin = SavedPin(name: "Downstairs", position: SIMD3<Float>(0, 0, -4.0), floor: 0)
        let nav = IndoorPathfinder.planRoute(
            from: SIMD2<Float>(0, 0),
            userForwardXZ: SIMD2<Float>(0, -1),
            userRightXZ: SIMD2<Float>(1, 0),
            to: pin,
            grid: grid,
            liveSnapshot: snap
        )
        XCTAssertTrue(nav.verbalInstruction.lowercased().contains("stairs going down"), "Verbal nav must announce stairs along the route")
    }
}
