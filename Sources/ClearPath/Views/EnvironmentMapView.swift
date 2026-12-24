import ClearPathCore
import SwiftUI

/// Full-screen live 2D environment map built as you walk around.
/// Uses exact dot-product projection onto `userRightXZ` / `userForwardXZ` so heading-up orientation
/// is always rock-solid and straight-ahead is always UP on screen.
struct EnvironmentMapView: View {
    let map: MapRenderSnapshot
    let snapshot: SpatialSnapshot
    let activeNavigation: ActiveNavigationState?
    let headingUp: Bool
    let pixelsPerMeter: CGFloat

    var body: some View {
        Canvas { context, size in
            let center = CGPoint(x: size.width * 0.5, y: size.height * 0.56)
            let userPos = map.userPositionXZ
            let forward = map.userForwardXZ
            let right = map.userRightXZ

            func worldToScreen(_ wx: Float, _ wz: Float) -> CGPoint {
                let worldXZ = SIMD2<Float>(wx, wz)
                let offsetMeters: SIMD2<Float>
                if headingUp {
                    offsetMeters = EnvironmentMapStore.projectWorldToHeadingUp(
                        worldXZ: worldXZ,
                        userXZ: userPos,
                        forwardXZ: forward,
                        rightXZ: right
                    )
                } else {
                    offsetMeters = worldXZ - userPos
                }
                return CGPoint(
                    x: center.x + CGFloat(offsetMeters.x) * pixelsPerMeter,
                    y: center.y + CGFloat(offsetMeters.y) * pixelsPerMeter
                )
            }

            // 1. Subtle 1-meter reference grid centered around user
            let gridRadiusMeters = Int(ceil(max(size.width, size.height) / pixelsPerMeter)) + 1
            let baseGX = Int(floor(userPos.x))
            let baseGZ = Int(floor(userPos.y))
            var gridPath = Path()
            for gx in (baseGX - gridRadiusMeters) ... (baseGX + gridRadiusMeters) {
                let p1 = worldToScreen(Float(gx), Float(baseGZ - gridRadiusMeters))
                let p2 = worldToScreen(Float(gx), Float(baseGZ + gridRadiusMeters))
                gridPath.move(to: p1)
                gridPath.addLine(to: p2)
            }
            for gz in (baseGZ - gridRadiusMeters) ... (baseGZ + gridRadiusMeters) {
                let p1 = worldToScreen(Float(baseGX - gridRadiusMeters), Float(gz))
                let p2 = worldToScreen(Float(baseGX + gridRadiusMeters), Float(gz))
                gridPath.move(to: p1)
                gridPath.addLine(to: p2)
            }
            context.stroke(gridPath, with: .color(Color.white.opacity(0.055)), lineWidth: 1)

            // 2. Explored walkable floor cells
            let cellPx = max(3.5, CGFloat(map.cellSize) * pixelsPerMeter)
            let halfCell = cellPx * 0.5
            for key in map.freeCells {
                let wx = (Float(key.gx) + 0.5) * map.cellSize
                let wz = (Float(key.gz) + 0.5) * map.cellSize
                let pt = worldToScreen(wx, wz)
                guard pt.x >= -cellPx, pt.x <= size.width + cellPx,
                      pt.y >= -cellPx, pt.y <= size.height + cellPx else { continue }
                let rect = CGRect(x: pt.x - halfCell, y: pt.y - halfCell, width: cellPx, height: cellPx)
                context.fill(Path(rect), with: .color(Color.teal.opacity(0.14)))
            }

            // 3. Occupied walls & furniture cells colored by material hardness
            for cell in map.occupiedCells {
                let wx = (Float(cell.key.gx) + 0.5) * map.cellSize
                let wz = (Float(cell.key.gz) + 0.5) * map.cellSize
                let pt = worldToScreen(wx, wz)
                guard pt.x >= -cellPx, pt.x <= size.width + cellPx,
                      pt.y >= -cellPx, pt.y <= size.height + cellPx else { continue }

                let rect = CGRect(x: pt.x - halfCell, y: pt.y - halfCell, width: cellPx, height: cellPx)
                let alpha = 0.35 + Double(cell.confidence) * 0.60
                let color: Color
                switch cell.kind {
                case .hard:
                    color = Color.orange.opacity(alpha)
                case .soft:
                    color = Color.purple.opacity(alpha)
                case .unknown:
                    color = Color.white.opacity(alpha * 0.72)
                case .free:
                    color = Color.teal.opacity(0.12)
                }
                context.fill(Path(roundedRect: rect, cornerRadius: 2), with: .color(color))
            }

            // 4. Walked breadcrumb path & learned staircase markers
            if map.pathPoints.count >= 2 {
                var trail = Path()
                let first = worldToScreen(map.pathPoints[0].x, map.pathPoints[0].y)
                trail.move(to: first)
                for p in map.pathPoints.dropFirst() {
                    trail.addLine(to: worldToScreen(p.x, p.y))
                }
                context.stroke(
                    trail,
                    with: .color(Color.mint.opacity(0.55)),
                    style: StrokeStyle(lineWidth: 2.5, lineCap: .round, lineJoin: .round)
                )
            }

            // Highlight walked stair nodes in warm gold so you can see where stairs connect floors
            for stairPt in map.stairPoints {
                let pt = worldToScreen(stairPt.x, stairPt.y)
                guard pt.x >= -20, pt.x <= size.width + 20,
                      pt.y >= -20, pt.y <= size.height + 20 else { continue }
                var dot = Path()
                dot.addEllipse(in: CGRect(x: pt.x - 5, y: pt.y - 5, width: 10, height: 10))
                context.fill(dot, with: .color(Color.yellow.opacity(0.85)))
                context.stroke(dot, with: .color(.black), lineWidth: 1)
            }

            // 5. Camera 90° field-of-view cone from user position
            let coneRadius = CGFloat(2.6) * pixelsPerMeter
            let headingScreenAngle: Double = headingUp
                ? -Double.pi / 2.0
                : Double(atan2(forward.y, forward.x))
            var fovCone = Path()
            fovCone.move(to: center)
            fovCone.addArc(
                center: center,
                radius: coneRadius,
                startAngle: .radians(headingScreenAngle - Double.pi / 4.0),
                endAngle: .radians(headingScreenAngle + Double.pi / 4.0),
                clockwise: false
            )
            fovCone.closeSubpath()
            context.fill(fovCone, with: .color(Color.cyan.opacity(0.08)))
            context.stroke(fovCone, with: .color(Color.cyan.opacity(0.22)), lineWidth: 1)

            // 6. Mapped & user-taught object pins
            for obj in map.objects {
                let pt = worldToScreen(obj.x, obj.z)
                guard pt.x >= -60, pt.x <= size.width + 60,
                      pt.y >= -40, pt.y <= size.height + 40 else { continue }

                let pinColor: Color
                switch obj.hardness {
                case .person: pinColor = .cyan
                case .soft: pinColor = .purple
                case .hard: pinColor = .orange
                case .unknown: pinColor = .white
                }

                let dotRadius: CGFloat = obj.isUserCorrected ? 6.5 : 4.5
                var pin = Path()
                pin.addEllipse(in: CGRect(x: pt.x - dotRadius, y: pt.y - dotRadius, width: dotRadius * 2, height: dotRadius * 2))
                context.fill(pin, with: .color(obj.isUserCorrected ? .yellow : pinColor))
                context.stroke(pin, with: .color(.black), lineWidth: 1.5)

                let prefix = obj.isUserCorrected ? "★ " : ""
                let labelText = Text("\(prefix)\(obj.name)")
                    .font(.caption2.weight(obj.isUserCorrected ? .bold : .semibold))
                    .foregroundColor(obj.isUserCorrected ? .yellow : .white.opacity(0.92))
                context.draw(labelText, at: CGPoint(x: pt.x, y: pt.y - 14))
            }

            // 7. Active A* Navigation route line & dropped pins
            if let nav = activeNavigation, nav.waypoints.count >= 2 {
                var routePath = Path()
                let firstPt = worldToScreen(nav.waypoints[0].x, nav.waypoints[0].y)
                routePath.move(to: firstPt)
                for wp in nav.waypoints.dropFirst() {
                    routePath.addLine(to: worldToScreen(wp.x, wp.y))
                }
                context.stroke(
                    routePath,
                    with: .color(Color.cyan.opacity(0.95)),
                    style: StrokeStyle(lineWidth: 4.0, lineCap: .round, lineJoin: .round, dash: [10, 6])
                )

                let destPt = worldToScreen(nav.destination.x, nav.destination.z)
                var destHalo = Path()
                destHalo.addEllipse(in: CGRect(x: destPt.x - 16, y: destPt.y - 16, width: 32, height: 32))
                context.stroke(destHalo, with: .color(.pink), lineWidth: 2.5)
            }

            for pin in map.pins {
                let pt = worldToScreen(pin.x, pin.z)
                guard pt.x >= -60, pt.x <= size.width + 60,
                      pt.y >= -40, pt.y <= size.height + 40 else { continue }

                let isActiveTarget = (activeNavigation?.destination.id == pin.id)
                var marker = Path()
                marker.addEllipse(in: CGRect(x: pt.x - 7, y: pt.y - 7, width: 14, height: 14))
                context.fill(marker, with: .color(isActiveTarget ? .pink : Color(red: 1.0, green: 0.35, blue: 0.65)))
                context.stroke(marker, with: .color(.white), lineWidth: 2)

                context.draw(
                    Text("📍 \(pin.name)")
                        .font(.caption.bold())
                        .foregroundColor(isActiveTarget ? .pink : .white),
                    at: CGPoint(x: pt.x, y: pt.y - 17)
                )
            }

            // 8. Live detected person marker (never baked into walls!)
            if let person = snapshot.nearestPerson {
                let pt = worldToScreen(person.worldPosition.x, person.worldPosition.z)
                var ring = Path()
                ring.addEllipse(in: CGRect(x: pt.x - 11, y: pt.y - 11, width: 22, height: 22))
                context.stroke(ring, with: .color(.cyan), lineWidth: 2.5)
                var core = Path()
                core.addEllipse(in: CGRect(x: pt.x - 5, y: pt.y - 5, width: 10, height: 10))
                context.fill(core, with: .color(.cyan))
                context.draw(
                    Text("Person")
                        .font(.caption2.bold())
                        .foregroundColor(.cyan),
                    at: CGPoint(x: pt.x, y: pt.y - 18)
                )
            }

            // 8. User position & directional arrow
            let arrowTip = CGPoint(
                x: center.x + CGFloat(cos(headingScreenAngle)) * 16,
                y: center.y + CGFloat(sin(headingScreenAngle)) * 16
            )
            let arrowLeft = CGPoint(
                x: center.x + CGFloat(cos(headingScreenAngle + 2.4)) * 10,
                y: center.y + CGFloat(sin(headingScreenAngle + 2.4)) * 10
            )
            let arrowRight = CGPoint(
                x: center.x + CGFloat(cos(headingScreenAngle - 2.4)) * 10,
                y: center.y + CGFloat(sin(headingScreenAngle - 2.4)) * 10
            )
            var arrow = Path()
            arrow.move(to: arrowTip)
            arrow.addLine(to: arrowLeft)
            arrow.addLine(to: center)
            arrow.addLine(to: arrowRight)
            arrow.closeSubpath()
            context.fill(arrow, with: .color(.white))
            context.stroke(arrow, with: .color(.cyan), lineWidth: 1.5)
        }
        .accessibilityHidden(true)
    }
}
