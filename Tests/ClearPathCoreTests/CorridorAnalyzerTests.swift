import ClearPathCore
import simd
import XCTest

final class CorridorAnalyzerTests: XCTestCase {
    private func makeLevelBasis(cameraY: Float = 1.2) -> CameraHeadingBasis {
        CameraHeadingBasis(
            position: SIMD3<Float>(0, cameraY, 0),
            horizontalForward: SIMD3<Float>(0, 0, -1),
            horizontalRight: SIMD3<Float>(1, 0, 0),
            pitchRadians: -15.0 * .pi / 180.0
        )
    }

    func testFloorPointsAreRejectedAsObstacles() {
        let analyzer = CorridorAnalyzer()
        analyzer.updateFloorPlaneY(0.0)
        let basis = makeLevelBasis(cameraY: 1.2)

        // Generate a dense flat floor at y = 0.0 from 0.5m to 3.5m ahead.
        var points: [SIMD3<Float>] = []
        for z in stride(from: Float(-0.5), through: Float(-3.5), by: -0.1) {
            for x in stride(from: Float(-1.0), through: Float(1.0), by: 0.1) {
                points.append(SIMD3<Float>(x, 0.02, z))
            }
        }

        let snap = analyzer.analyze(worldPoints: points, basis: basis, timestamp: 1.0)
        XCTAssertEqual(snap.nearestProximity, .clear)
        XCTAssertEqual(snap.dropOff, .none)
        XCTAssertGreaterThan(snap.centerDistanceMeters, 4.0)
    }

    func testWallDirectlyAheadTriggersStopAndFindsOpenRightGap() {
        let analyzer = CorridorAnalyzer()
        analyzer.updateFloorPlaneY(0.0)
        let basis = makeLevelBasis(cameraY: 1.2)

        var points: [SIMD3<Float>] = []
        // Wall blocking left and center at 0.65m ahead (x from -0.8m to +0.15m, height 0.3m to 1.8m).
        for x in stride(from: Float(-0.8), through: Float(0.15), by: 0.08) {
            for y in stride(from: Float(0.3), through: Float(1.8), by: 0.15) {
                points.append(SIMD3<Float>(x, y, -0.65))
            }
        }

        let snap = analyzer.analyze(
            worldPoints: points,
            basis: basis,
            timestamp: 1.0,
            surfaceLookup: { _ in .wall }
        )

        XCTAssertEqual(snap.sectors[Sector.center.rawValue].proximity, .stop)
        XCTAssertEqual(snap.nearestSurface, .wall)
        XCTAssertLessThan(snap.centerDistanceMeters, 0.75)

        // Open path should point to the right (positive azimuth).
        let openAz = try? XCTUnwrap(snap.clearestHeadingAzimuthRadians)
        XCTAssertNotNil(openAz)
        if let az = openAz {
            XCTAssertGreaterThan(az, 10.0 * .pi / 180.0)
        }

        let alert = CueFormatter.automaticAlert(snap)
        XCTAssertEqual(alert?.urgent, true)
        XCTAssertTrue(alert?.text.contains("Stop") ?? false)
    }

    func testDescendingStairsConfirmDropOffAfterThreeFrames() {
        let analyzer = CorridorAnalyzer()
        analyzer.updateFloorPlaneY(0.0)
        let basis = makeLevelBasis(cameraY: 1.2)

        // Points 0.40m below the known floor plane directly ahead (stairs going down).
        var dropPoints: [SIMD3<Float>] = []
        for x in stride(from: Float(-0.3), through: Float(0.3), by: 0.1) {
            for z in stride(from: Float(-1.0), through: Float(-1.6), by: -0.15) {
                dropPoints.append(SIMD3<Float>(x, -0.40, z))
            }
        }

        let s1 = analyzer.analyze(worldPoints: dropPoints, basis: basis, timestamp: 1.0)
        let s2 = analyzer.analyze(worldPoints: dropPoints, basis: basis, timestamp: 1.1)
        let s3 = analyzer.analyze(worldPoints: dropPoints, basis: basis, timestamp: 1.2)

        XCTAssertEqual(s1.dropOff, .possible)
        XCTAssertEqual(s2.dropOff, .possible)
        XCTAssertEqual(s3.dropOff, .confirmed)
    }

    func testPortraitCameraUnprojectionMapsRightAndUpCorrectly() {
        // Construct a camera transform representing an iPhone held upright in portrait facing -Z:
        // ARKit landscape-right +X points down (-Y_world), +Y points right (+X_world), -Z points forward (-Z_world).
        let camTransform = simd_float4x4(columns: (
            SIMD4<Float>(0, -1, 0, 0), // cam +X -> world -Y
            SIMD4<Float>(1, 0, 0, 0),  // cam +Y -> world +X
            SIMD4<Float>(0, 0, 1, 0),  // cam +Z -> world +Z (so cam -Z -> world -Z)
            SIMD4<Float>(0, 1.2, 0, 1) // camera at y = 1.2m
        ))

        let intrinsics = simd_float3x3(columns: (
            SIMD3<Float>(1000, 0, 0),
            SIMD3<Float>(0, 1000, 0),
            SIMD3<Float>(960, 720, 1)
        ))

        // Center pixel at 2.0m depth -> straight ahead at (0, 1.2, -2.0)
        let centerPt = CorridorAnalyzer.unprojectDepthPixel(
            du: 128, dv: 96,
            depthWidth: 256, depthHeight: 192,
            imageWidth: 1920, imageHeight: 1440,
            depthMeters: 2.0,
            intrinsics: intrinsics,
            cameraTransform: camTransform
        )
        XCTAssertEqual(centerPt.z, -2.0, accuracy: 0.05)
        XCTAssertEqual(centerPt.x, 0.0, accuracy: 0.05)
        XCTAssertEqual(centerPt.y, 1.2, accuracy: 0.05)

        // Upper half of landscape buffer (dv = 20 < 96) is to the RIGHT in portrait (+X_world).
        let rightPt = CorridorAnalyzer.unprojectDepthPixel(
            du: 128, dv: 20,
            depthWidth: 256, depthHeight: 192,
            imageWidth: 1920, imageHeight: 1440,
            depthMeters: 2.0,
            intrinsics: intrinsics,
            cameraTransform: camTransform
        )
        XCTAssertGreaterThan(rightPt.x, 0.5)
    }

    func testCameraBasisTiltDetection() {
        let analyzer = CorridorAnalyzer()
        // Pointing 30° upward -> tooHigh
        let highBasis = CameraHeadingBasis(
            position: SIMD3<Float>(0, 1.2, 0),
            horizontalForward: SIMD3<Float>(0, 0, -1),
            horizontalRight: SIMD3<Float>(1, 0, 0),
            pitchRadians: 30.0 * .pi / 180.0
        )
        let snap = analyzer.analyze(worldPoints: [], basis: highBasis, timestamp: 1.0)
        XCTAssertEqual(snap.tiltStatus, .tooHigh)
    }
}
