import ClearPathCore
import SwiftUI

struct ContentView: View {
    @StateObject private var coordinator = NavigationCoordinator()
    @Environment(\.scenePhase) private var scenePhase
    @State private var showGuideSheet = false

    var body: some View {
        ZStack {
            backgroundColor
                .ignoresSafeArea()

            VStack(spacing: 14) {
                topStatusBar

                // Full-area eyes-closed gesture pad & live LiDAR radar
                VStack(spacing: 12) {
                    hazardHeadline

                    RadarView(snapshot: coordinator.snapshot, isPaused: coordinator.isPaused)
                        .frame(maxHeight: 270)

                    sectorStrip

                    lastCueBanner

                    Text("Tap: Describe · Double-tap: Pause · Swipe: Mode · Hold: Calibrate Floor")
                        .font(.footnote)
                        .foregroundStyle(.white.opacity(0.65))
                        .multilineTextAlignment(.center)
                        .padding(.horizontal)
                }
                .frame(maxWidth: .infinity, maxHeight: .infinity)
                .contentShape(Rectangle())
                .gesture(
                    DragGesture(minimumDistance: 45, coordinateSpace: .local)
                        .onEnded { value in
                            guard abs(value.translation.width) > abs(value.translation.height) else { return }
                            coordinator.cycleFeedbackMode(forward: value.translation.width < 0)
                        }
                )
                .onLongPressGesture(minimumDuration: 0.75) {
                    coordinator.recalibrateFloor()
                }
                .onTapGesture(count: 2) {
                    coordinator.togglePause()
                }
                .onTapGesture(count: 1) {
                    coordinator.describeSceneOnDemand()
                }
                .accessibilityElement(children: .ignore)
                .accessibilityLabel("Navigation Radar Pad")
                .accessibilityValue(CueFormatter.describeScene(coordinator.snapshot))
                .accessibilityHint("Tap to hear what is ahead. Double tap to pause or resume. Swipe left or right to change feedback mode.")

                bottomControls
            }
            .padding(.horizontal, 16)
            .padding(.vertical, 12)
        }
        .preferredColorScheme(.dark)
        .onAppear {
            coordinator.start()
        }
        .onChange(of: scenePhase) { newPhase in
            switch newPhase {
            case .active:
                if !coordinator.isRunning && coordinator.hardwareSupported {
                    coordinator.start()
                }
            case .background:
                coordinator.stop()
            case .inactive:
                break
            @unknown default:
                break
            }
        }
        .sheet(isPresented: $showGuideSheet) {
            EyesClosedGuideSheet(
                onPreviewTone: { hardness, azimuth in
                    coordinator.previewTone(hardness: hardness, azimuthRadians: azimuth)
                }
            )
        }
    }

    private var backgroundColor: Color {
        if coordinator.isPaused {
            return Color(red: 0.08, green: 0.09, blue: 0.12)
        }
        if coordinator.snapshot.dropOff == .confirmed {
            return Color(red: 0.35, green: 0.04, blue: 0.06)
        }
        if coordinator.snapshot.nearestHardness == .person && coordinator.snapshot.nearestProximity >= .caution {
            return Color(red: 0.04, green: 0.16, blue: 0.24)
        }
        if coordinator.snapshot.nearestHardness == .soft && coordinator.snapshot.nearestProximity >= .caution {
            return Color(red: 0.14, green: 0.07, blue: 0.22)
        }
        switch coordinator.snapshot.nearestProximity {
        case .stop:
            return Color(red: 0.28, green: 0.05, blue: 0.06)
        case .caution:
            return Color(red: 0.20, green: 0.12, blue: 0.03)
        case .notice, .clear:
            return Color(red: 0.05, green: 0.07, blue: 0.10)
        }
    }

    private var topStatusBar: some View {
        HStack {
            VStack(alignment: .leading, spacing: 2) {
                Text("ClearPath LiDAR")
                    .font(.headline)
                    .foregroundStyle(.white)
                Text(coordinator.statusBanner)
                    .font(.caption)
                    .foregroundStyle(.white.opacity(0.75))
                    .lineLimit(1)
            }
            Spacer()
            Button {
                showGuideSheet = true
            } label: {
                Image(systemName: "questionmark.circle.fill")
                    .font(.title2)
                    .foregroundStyle(.white.opacity(0.85))
            }
            .accessibilityLabel("Usage guide and tone tester")
        }
    }

    private var hazardHeadline: some View {
        VStack(spacing: 4) {
            if !coordinator.hardwareSupported {
                Text("LiDAR Not Available")
                    .font(.title.bold())
                    .foregroundStyle(.red)
            } else if coordinator.isPaused {
                Text("PAUSED")
                    .font(.system(size: 40, weight: .bold, design: .rounded))
                    .foregroundStyle(.white.opacity(0.7))
            } else if coordinator.snapshot.dropOff == .confirmed {
                Text("DROP-OFF AHEAD")
                    .font(.system(size: 34, weight: .heavy, design: .rounded))
                    .foregroundStyle(.red)
            } else {
                let center = coordinator.snapshot.sectors[Sector.center.rawValue]
                Text(distanceDisplay(center.distanceMeters))
                    .font(.system(size: 46, weight: .bold, design: .rounded).monospacedDigit())
                    .foregroundStyle(colorFor(reading: center))

                HStack(spacing: 8) {
                    if center.proximity == .clear {
                        Text("Clear ahead")
                            .font(.title3.weight(.semibold))
                            .foregroundStyle(.white.opacity(0.9))
                    } else {
                        let desc = CueFormatter.describedObject(center)
                        Text("\(desc.prefix(1).uppercased() + desc.dropFirst()) ahead")
                            .font(.title3.weight(.semibold))
                            .foregroundStyle(.white.opacity(0.92))

                        hardnessBadge(center.hardness)
                    }
                }

                if let person = coordinator.snapshot.nearestPerson,
                   person.distanceMeters <= 3.5,
                   center.surfaceKind != .person {
                    Label(
                        "Person \(CueFormatter.directionPhrase(azimuthRadians: person.azimuthRadians)) · \(String(format: "%.1fm", person.distanceMeters))",
                        systemImage: "figure.stand"
                    )
                    .font(.caption.weight(.semibold))
                    .foregroundStyle(.cyan)
                    .padding(.top, 2)
                }
            }
        }
    }

    @ViewBuilder
    private func hardnessBadge(_ hardness: SurfaceHardness) -> some View {
        switch hardness {
        case .person:
            Label("Person", systemImage: "figure.stand")
                .font(.caption.bold())
                .padding(.horizontal, 8)
                .padding(.vertical, 3)
                .background(Color.cyan.opacity(0.25), in: Capsule())
                .foregroundStyle(.cyan)
        case .soft:
            Text("SOFT")
                .font(.caption2.bold())
                .padding(.horizontal, 8)
                .padding(.vertical, 3)
                .background(Color.purple.opacity(0.35), in: Capsule())
                .foregroundStyle(.purple)
        case .hard:
            Text("HARD")
                .font(.caption2.bold())
                .padding(.horizontal, 8)
                .padding(.vertical, 3)
                .background(Color.orange.opacity(0.30), in: Capsule())
                .foregroundStyle(.orange)
        case .unknown:
            EmptyView()
        }
    }

    private var sectorStrip: some View {
        HStack(spacing: 8) {
            ForEach(coordinator.snapshot.sectors) { reading in
                VStack(spacing: 2) {
                    Text(shortSectorLabel(reading.sector))
                        .font(.caption2.bold())
                        .foregroundStyle(.white.opacity(0.65))
                    Text(reading.distanceMeters >= 4.0 ? "4m+" : String(format: "%.1fm", reading.distanceMeters))
                        .font(.caption.monospacedDigit().bold())
                        .foregroundStyle(colorFor(reading: reading))
                    Text(shortHardnessTag(reading))
                        .font(.system(size: 10, weight: .bold))
                        .foregroundStyle(tagColor(reading))
                }
                .frame(maxWidth: .infinity)
                .padding(.vertical, 7)
                .background(Color.white.opacity(0.08), in: RoundedRectangle(cornerRadius: 10))
            }
        }
    }

    private var lastCueBanner: some View {
        HStack(spacing: 8) {
            Image(systemName: coordinator.isHeadphonesConnected ? "airpodspro" : "speaker.wave.2.fill")
                .foregroundStyle(.cyan)
            Text(coordinator.lastSpokenCue)
                .font(.subheadline)
                .foregroundStyle(.white.opacity(0.9))
                .lineLimit(2)
            Spacer()
        }
        .padding(.horizontal, 12)
        .padding(.vertical, 10)
        .background(Color.white.opacity(0.08), in: RoundedRectangle(cornerRadius: 12))
    }

    private var bottomControls: some View {
        HStack(spacing: 12) {
            Button {
                coordinator.cycleFeedbackMode(forward: true)
            } label: {
                Label(coordinator.feedbackMode.displayName, systemImage: "waveform")
                    .font(.subheadline.weight(.semibold))
                    .lineLimit(1)
                    .frame(maxWidth: .infinity)
                    .padding(.vertical, 14)
                    .background(Color.white.opacity(0.14), in: RoundedRectangle(cornerRadius: 14))
                    .foregroundStyle(.white)
            }

            Button {
                coordinator.togglePause()
            } label: {
                Label(coordinator.isPaused ? "Resume" : "Pause",
                      systemImage: coordinator.isPaused ? "play.fill" : "pause.fill")
                    .font(.subheadline.weight(.semibold))
                    .padding(.horizontal, 18)
                    .padding(.vertical, 14)
                    .background(coordinator.isPaused ? Color.green : Color.orange, in: RoundedRectangle(cornerRadius: 14))
                    .foregroundStyle(.black)
            }
        }
    }

    private func distanceDisplay(_ meters: Float) -> String {
        if meters >= 4.0 { return "4.0m+" }
        return String(format: "%.1f m", meters)
    }

    private func shortSectorLabel(_ sector: Sector) -> String {
        switch sector {
        case .farLeft: return "FL"
        case .left: return "L"
        case .center: return "FWD"
        case .right: return "R"
        case .farRight: return "FR"
        }
    }

    private func shortHardnessTag(_ reading: SectorReading) -> String {
        guard reading.proximity != .clear else { return "·" }
        switch reading.hardness {
        case .person: return "PERSON"
        case .soft: return "SOFT"
        case .hard: return "HARD"
        case .unknown: return "OBJ"
        }
    }

    private func tagColor(_ reading: SectorReading) -> Color {
        guard reading.proximity != .clear else { return .white.opacity(0.25) }
        switch reading.hardness {
        case .person: return .cyan
        case .soft: return .purple
        case .hard: return .orange
        case .unknown: return .white.opacity(0.6)
        }
    }

    private func colorFor(reading: SectorReading) -> Color {
        if reading.proximity == .clear { return .green }
        if reading.hardness == .person { return .cyan }
        if reading.hardness == .soft {
            return reading.proximity == .stop ? .pink : .purple
        }
        switch reading.proximity {
        case .clear: return .green
        case .notice: return .yellow
        case .caution: return .orange
        case .stop: return .red
        }
    }
}

private struct EyesClosedGuideSheet: View {
    @Environment(\.dismiss) private var dismiss
    let onPreviewTone: (SurfaceHardness, Float) -> Void

    var body: some View {
        NavigationStack {
            List {
                Section("Test Stereo Tones (Wear Headphones)") {
                    Button {
                        onPreviewTone(.hard, -0.55)
                    } label: {
                        Label("Hard Object (Left Ear) — Crisp knock", systemImage: "square.fill")
                            .foregroundStyle(.orange)
                    }
                    Button {
                        onPreviewTone(.soft, 0.55)
                    } label: {
                        Label("Soft Object (Right Ear) — Warm low hum", systemImage: "cloud.fill")
                            .foregroundStyle(.purple)
                    }
                    Button {
                        onPreviewTone(.person, 0.0)
                    } label: {
                        Label("Person (Center) — Two-note musical chime", systemImage: "figure.stand")
                            .foregroundStyle(.cyan)
                    }
                }

                Section("Feedback Modes (Swipe Left / Right)") {
                    LabeledContent("Sonar Only", value: "Pure 3D stereo pings, no voice/haptics")
                    LabeledContent("Sonar & Haptics", value: "3D pings + vibrations, no voice")
                    LabeledContent("Sonar, Haptics & Voice", value: "All cues (calm indoor alerts)")
                    LabeledContent("Haptics Only", value: "Silent tactile mode")
                    LabeledContent("Voice Assistant", value: "Spoken alerts only")
                }

                Section("Eyes-Closed Gestures (Anywhere on Screen)") {
                    LabeledContent("Single Tap", value: "Describe what's ahead + open-path chime")
                    LabeledContent("Double Tap", value: "Pause / Resume")
                    LabeledContent("Swipe Left / Right", value: "Switch feedback mode")
                    LabeledContent("Long Press", value: "Recalibrate floor height")
                }

                Section("How to Hold & Safety") {
                    Text("Hold the iPhone upright (portrait) around chest height, tilted ~15° downward. LiDAR can miss clear glass, mirrors, very thin chair legs, and matte-black surfaces—walk slowly and prioritize safety.")
                }
            }
            .navigationTitle("ClearPath Guide")
            .toolbar {
                ToolbarItem(placement: .confirmationAction) {
                    Button("Done") { dismiss() }
                }
            }
        }
    }
}
