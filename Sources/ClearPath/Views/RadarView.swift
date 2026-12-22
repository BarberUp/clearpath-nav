import ClearPathCore
import SwiftUI

/// High-contrast top-down polar LiDAR radar for visual testing and sighted spotters.
struct RadarView: View {
    let snapshot: SpatialSnapshot
    let isPaused: Bool

    private let maxDisplayRange: CGFloat = 4.0

    var body: some View {
        GeometryReader { geo in
            Canvas { context, size in
                let origin = CGPoint(x: size.width / 2, y: size.height - 26)
                let maxRadius = min(size.width * 0.46, size.height - 44)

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

                // Draw 19 polar depth wedges from -45° to +45°
                let bins = snapshot.polarBinsMeters
                let count = bins.count
                if count > 0 {
                    let spanDeg = 90.0 / Double(count)
                    for i in 0 ..< count {
                        let startDeg = -135.0 + Double(i) * spanDeg
                        let endDeg = startDeg + spanDeg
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

                        let wedgeColor = color(for: bins[i]).opacity(isPaused ? 0.25 : 0.52)
                        context.fill(wedge, with: .color(wedgeColor))

                        // Bright outer edge showing detected surface boundary
                        var rim = Path()
                        rim.addArc(
                            center: origin,
                            radius: r,
                            startAngle: .degrees(startDeg),
                            endAngle: .degrees(endDeg),
                            clockwise: false
                        )
                        context.stroke(rim, with: .color(color(for: bins[i])), lineWidth: 3.0)
                    }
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
                    context.stroke(line, with: .color(.cyan), style: StrokeStyle(lineWidth: 3, lineCap: .round, dash: [6, 5]))

                    var dot = Path()
                    dot.addEllipse(in: CGRect(x: tip.x - 5, y: tip.y - 5, width: 10, height: 10))
                    context.fill(dot, with: .color(.cyan))
                }

                // User origin marker
                var userDot = Path()
                userDot.addEllipse(in: CGRect(x: origin.x - 7, y: origin.y - 7, width: 14, height: 14))
                context.fill(userDot, with: .color(.white))
            }
        }
        .accessibilityHidden(true)
    }

    private func color(for meters: Float) -> Color {
        if meters < 0.75 {
            return .red
        } else if meters < 1.35 {
            return .orange
        } else if meters < 2.30 {
            return .yellow
        } else {
            return .green
        }
    }
}
