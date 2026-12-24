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

    func testWalkedPathRoutingNeverCutsThroughUnscannedWallsAndFollowsMultiFloorStairs() {
        let store = EnvironmentMapStore(cellSize: 0.16)

        // Simulate walking:
        // 1. Start downstairs at (0, 0, 0) -> walk East along hallway to (2.0, 0, 0) -> bottom of stairs
        // 2. Climb stairs North from (2.0, 0, 0) up to (2.0, 2.4, -3.0)
        // 3. Walk West upstairs to (0.0, 2.4, -3.0) and drop an upstairs "Bedroom" pin!
        // Notice: there is NO wall scanned between (0, 0, 0) and (0, 0, -3.0), yet walked-path routing
        // MUST route East to the stairs, UP the stairs, and West — NEVER through unscanned space!
        let walkSteps: [(SIMD3<Float>, Int)] = [
            (SIMD3<Float>(0.0, 0.0, 0.0), 0),
            (SIMD3<Float>(0.5, 0.0, 0.0), 0),
            (SIMD3<Float>(1.0, 0.0, 0.0), 0),
            (SIMD3<Float>(1.5, 0.0, 0.0), 0),
            (SIMD3<Float>(2.0, 0.0, 0.0), 0),
            // Climbing stairs North
            (SIMD3<Float>(2.0, 0.4, -0.5), 0),
            (SIMD3<Float>(2.0, 0.8, -1.0), 0),
            (SIMD3<Float>(2.0, 1.2, -1.5), 0),
            (SIMD3<Float>(2.0, 1.6, -2.0), 1),
            (SIMD3<Float>(2.0, 2.0, -2.5), 1),
            (SIMD3<Float>(2.0, 2.4, -3.0), 1),
            // Upstairs hallway West back over x = 0
            (SIMD3<Float>(1.5, 2.4, -3.0), 1),
            (SIMD3<Float>(1.0, 2.4, -3.0), 1),
            (SIMD3<Float>(0.5, 2.4, -3.0), 1),
            (SIMD3<Float>(0.0, 2.4, -3.0), 1)
        ]

        for (footPos, fl) in walkSteps {
            let basis = makeLevelBasis(position: SIMD3<Float>(footPos.x, footPos.y + 1.2, footPos.z))
            store.ingestFrame(worldPoints: [], basis: basis, floorY: footPos.y, floorLevel: fl)
        }

        let upstairsPin = store.addPin(name: "Bedroom", at: SIMD3<Float>(0.0, 2.4, -3.0), floor: 1)
        let walkedNodes = store.walkedGraph()
        XCTAssertTrue(walkedNodes.contains(where: { $0.isStairNode }), "Climbing nodes must auto-tag as stairs")

        // A. Standing downstairs at (0, 0, -3.0) DIRECTLY UNDERNEATH the upstairs pin must NOT falsely arrive!
        let navBelow = IndoorPathfinder.planWalkedRoute(
            from: SIMD3<Float>(0.0, 0.0, 0.0),
            userForwardXZ: SIMD2<Float>(0, -1),
            userRightXZ: SIMD2<Float>(1, 0),
            to: upstairsPin,
            walkedNodes: walkedNodes
        )
        XCTAssertFalse(navBelow.hasArrived)
        // Must steer RIGHT (+X) toward the walked hallway & stairs, NOT straight ahead (-Z) through unscanned space!
        XCTAssertGreaterThan(navBelow.headingErrorRadians, 0.5, "Must follow walked path East toward stairs, not cut straight North")

        // B. Approaching the bottom of the stairs at (1.5, 0.0, 0.0) proactively announces upcoming stairs UP!
        let navNearStairs = IndoorPathfinder.planWalkedRoute(
            from: SIMD3<Float>(1.5, 0.0, 0.0),
            userForwardXZ: SIMD2<Float>(1, 0),
            userRightXZ: SIMD2<Float>(0, 1),
            to: upstairsPin,
            walkedNodes: walkedNodes
        )
        if case .goingUp(let stairDist) = navNearStairs.upcomingStairs {
            XCTAssertEqual(stairDist, 0.5, accuracy: 0.1)
        } else {
            XCTFail("Expected proactive .goingUp stairs forecast near bottom of stairs, got \(navNearStairs.upcomingStairs)")
        }
        XCTAssertTrue(navNearStairs.verbalInstruction.lowercased().contains("stairs going up"))

        // B2. Approaching the top of the stairs going back downstairs proactively announces stairs DOWN!
        let downstairsPin = store.addPin(name: "Front Door", at: SIMD3<Float>(0.0, 0.0, 0.0), floor: 0)
        let navNearTopOfStairs = IndoorPathfinder.planWalkedRoute(
            from: SIMD3<Float>(1.5, 2.4, -3.0),
            userForwardXZ: SIMD2<Float>(1, 0),
            userRightXZ: SIMD2<Float>(0, 1),
            to: downstairsPin,
            walkedNodes: walkedNodes
        )
        if case .goingDown(let stairDist) = navNearTopOfStairs.upcomingStairs {
            XCTAssertEqual(stairDist, 0.5, accuracy: 0.1)
        } else {
            XCTFail("Expected proactive .goingDown stairs forecast near top of stairs, got \(navNearTopOfStairs.upcomingStairs)")
        }
        XCTAssertTrue(navNearTopOfStairs.verbalInstruction.lowercased().contains("stairs going down"))

        // C. Standing upstairs within 0.5m of the pin triggers true 3D arrival!
        let navArrived = IndoorPathfinder.planWalkedRoute(
            from: SIMD3<Float>(0.3, 2.4, -3.0),
            userForwardXZ: SIMD2<Float>(-1, 0),
            userRightXZ: SIMD2<Float>(0, -1),
            to: upstairsPin,
            walkedNodes: walkedNodes
        )
        XCTAssertTrue(navArrived.hasArrived)
    }

    func testPortraitSceneKitCameraTransformMatchesPhoneRightUpForward() {
        let arkitTransform = simd_float4x4(columns: (
            SIMD4<Float>(0, -1, 0, 0),
            SIMD4<Float>(1, 0, 0, 0),
            SIMD4<Float>(0, 0, 1, 0),
            SIMD4<Float>(1.5, 1.2, -2.0, 1)
        ))

        let scnTransform = IndoorPathfinder.portraitSceneKitCameraTransform(from: arkitTransform)
        let right = scnTransform * SIMD4<Float>(1, 0, 0, 0)
        let up = scnTransform * SIMD4<Float>(0, 1, 0, 0)
        let forward = scnTransform * SIMD4<Float>(0, 0, -1, 0)
        XCTAssertEqual(right.x, 1, accuracy: 0.001)
        XCTAssertEqual(up.y, 1, accuracy: 0.001)
        XCTAssertEqual(forward.z, -1, accuracy: 0.001)
    }

    func testVerbalNavigationAnnouncesLiveStairsAlongRoute() {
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

        let nodes = [
            WalkedNode(id: 0, position: SIMD3<Float>(0, 0, 0), floor: 0, neighbors: [1]),
            WalkedNode(id: 1, position: SIMD3<Float>(0, 0, -4.0), floor: 0, neighbors: [0])
        ]
        let pin = SavedPin(name: "Downstairs", position: SIMD3<Float>(0, 0, -4.0), floor: 0)
        let nav = IndoorPathfinder.planWalkedRoute(
            from: SIMD3<Float>(0, 0, 0),
            userForwardXZ: SIMD2<Float>(0, -1),
            userRightXZ: SIMD2<Float>(1, 0),
            to: pin,
            walkedNodes: nodes,
            liveSnapshot: snap
        )
        XCTAssertTrue(nav.verbalInstruction.lowercased().contains("stairs going down"))
    }
}
