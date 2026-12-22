import ClearPathCore
import SwiftUI

/// High-contrast top-down polar LiDAR radar showing distance, Hard/Soft/Person tags, and clearest open path.
struct RadarView: View {
    let snapshot: SpatialSnapshot
    let isPaused: Bool

    private let maxDisplayRange: CGFloat = 4.0

    var body: some View {
        GeometryReader { _ in
            Canvas { context, size in
                let origin = CGPoint(x: size.width / 2, y: size.height - 12)
                let maxRadius = min(size.width * 0.46, size.height - 22)

                // Draw range arcs (1m, 2m, 3m, 4m)
                for ringMeters in [1.0, 2.0, 3.0, 4.0] {
                    let r = maxRadius * CGFloat(ringMeters / Double(maxDisplayRange))
                    var arc = Path()
                    arc.addArc(
                        center: origin,
                        radius: r,
                        startAngle: .degrees(-135),
                        endAngle: .degrees(-45),
                        clockwise: false
                    )
                    context.stroke(
                        arc,
                        with: .color(Color.white.opacity(ringMeters == 1.0 ? 0.30 : 0.16)),
                        lineWidth: ringMeters == 1.0 ? 1.5 : 1.0
                    )

                    if size.width > 180 {
                        let labelPoint = CGPoint(
                            x: origin.x + r * CGFloat(cos(-Double.pi / 4.0)) + 12,
                            y: origin.y + r * CGFloat(sin(-Double.pi / 4.0))
                        )
                        context.draw(
                            Text("\(Int(ringMeters))m")
                                .font(.caption2.monospacedDigit())
                                .foregroundColor(.white.opacity(0.55)),
                            at: labelPoint
                        )
                    }
                }

                // Draw 19 polar depth wedges from -45° to +45°
                let bins = snapshot.polarBinsMeters
                let count = bins.count
                if count > 0 {
                    let spanDeg = 90.0 / Double(count)
                    for i in 0 ..< count {
                        let startDeg = -135.0 + Double(i) * spanDeg
                        let endDeg = startDeg + spanDeg
                        let midAzRad = Float((-45.0 + (Double(i) + 0.5) * spanDeg) * .pi / 180.0)
                        let sector = Sector.from(azimuthRadians: midAzRad)
                        let hardness = sector.map { snapshot.sectors[$0.rawValue].hardness } ?? .unknown

                        let dist = min(CGFloat(bins[i]), maxDisplayRange)
                        let r = maxRadius * (dist / maxDisplayRange)

                        var wedge = Path()
                        wedge.move(to: origin)
                        wedge.addArc(
                            center: origin,
                            radius: r,
                            startAngle: .degrees(startDeg),
                            endAngle: .degrees(endDeg),
                            clockwise: false
                        )
                        wedge.closeSubpath()

                        let baseColor = color(for: bins[i], hardness: hardness)
                        context.fill(wedge, with: .color(baseColor.opacity(isPaused ? 0.22 : 0.48)))

                        var rim = Path()
                        rim.addArc(
                            center: origin,
                            radius: r,
                            startAngle: .degrees(startDeg),
                            endAngle: .degrees(endDeg),
                            clockwise: false
                        )
                        context.stroke(rim, with: .color(baseColor), lineWidth: 3.0)
                    }
                }

                // Highlight detected person with a glowing cyan marker on the radar
                if !isPaused, let person = snapshot.nearestPerson, person.distanceMeters <= Float(maxDisplayRange) {
                    let angleRad = -Double.pi / 2 + Double(person.azimuthRadians)
                    let r = maxRadius * CGFloat(person.distanceMeters) / maxDisplayRange
                    let pt = CGPoint(
                        x: origin.x + r * CGFloat(cos(angleRad)),
                        y: origin.y + r * CGFloat(sin(angleRad))
                    )
                    var halo = Path()
                    halo.addEllipse(in: CGRect(x: pt.x - 12, y: pt.y - 12, width: 24, height: 24))
                    context.stroke(halo, with: .color(.cyan), lineWidth: 2.5)

                    var core = Path()
                    core.addEllipse(in: CGRect(x: pt.x - 6, y: pt.y - 6, width: 12, height: 12))
                    context.fill(core, with: .color(.cyan))
                }

                // Draw clearest open-path arrow
                if !isPaused, let openAz = snapshot.clearestHeadingAzimuthRadians {
                    let angleRad = -Double.pi / 2 + Double(openAz)
                    let arrowLen = maxRadius * min(1.0, CGFloat(snapshot.clearestHeadingDistanceMeters) / maxDisplayRange) * 0.85
                    let tip = CGPoint(
                        x: origin.x + arrowLen * CGFloat(cos(angleRad)),
                        y: origin.y + arrowLen * CGFloat(sin(angleRad))
                    )
                    var line = Path()
                    line.move(to: origin)
                    line.addLine(to: tip)
                    context.stroke(line, with: .color(.mint), style: StrokeStyle(lineWidth: 2.5, lineCap: .round, dash: [6, 5]))

                    var dot = Path()
                    dot.addEllipse(in: CGRect(x: tip.x - 4, y: tip.y - 4, width: 8, height: 8))
                    context.fill(dot, with: .color(.mint))
                }

                // User origin marker
                var userDot = Path()
                userDot.addEllipse(in: CGRect(x: origin.x - 7, y: origin.y - 7, width: 14, height: 14))
                context.fill(userDot, with: .color(.white))
            }
        }
        .accessibilityHidden(true)
    }

    private func color(for meters: Float, hardness: SurfaceHardness) -> Color {
        if meters >= 2.40 {
            return .green
        }
        switch hardness {
        case .person:
            return .cyan
        case .soft:
            return meters < 0.70 ? .pink : .purple
        case .hard, .unknown:
            if meters < 0.70 {
                return .red
            } else if meters < 1.35 {
                return .orange
            } else {
                return .yellow
            }
        }
    }
}
