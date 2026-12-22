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
                        .frame(maxHeight: 280)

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
            EyesClosedGuideSheet()
        }
    }

    private var backgroundColor: Color {
        if coordinator.isPaused {
            return Color(red: 0.08, green: 0.09, blue: 0.12)
        }
        if coordinator.snapshot.dropOff == .confirmed {
            return Color(red: 0.35, green: 0.04, blue: 0.06)
        }
        switch coordinator.snapshot.nearestProximity {
        case .stop:
            return Color(red: 0.28, green: 0.05, blue: 0.06)
        case .caution:
            return Color(red: 0.22, green: 0.13, blue: 0.03)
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
            .accessibilityLabel("Usage and safety guide")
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
                Text(distanceDisplay(coordinator.snapshot.centerDistanceMeters))
                    .font(.system(size: 46, weight: .bold, design: .rounded).monospacedDigit())
                    .foregroundStyle(colorFor(coordinator.snapshot.sectors[Sector.center.rawValue].proximity))

                let center = coordinator.snapshot.sectors[Sector.center.rawValue]
                Text(center.proximity == .clear
                     ? "Clear ahead"
                     : "\(center.surfaceKind.spokenNoun.capitalized) ahead")
                    .font(.title3.weight(.semibold))
                    .foregroundStyle(.white.opacity(0.9))
            }
        }
    }

    private var sectorStrip: some View {
        HStack(spacing: 8) {
            ForEach(coordinator.snapshot.sectors) { reading in
                VStack(spacing: 3) {
                    Text(shortSectorLabel(reading.sector))
                        .font(.caption2.bold())
                        .foregroundStyle(.white.opacity(0.65))
                    Text(reading.distanceMeters >= 4.0 ? "4m+" : String(format: "%.1fm", reading.distanceMeters))
                        .font(.caption.monospacedDigit().bold())
                        .foregroundStyle(colorFor(reading.proximity))
                }
                .frame(maxWidth: .infinity)
                .padding(.vertical, 8)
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

    private func colorFor(_ level: ProximityLevel) -> Color {
        switch level {
        case .clear: return .green
        case .notice: return .yellow
        case .caution: return .orange
        case .stop: return .red
        }
    }
}

private struct EyesClosedGuideSheet: View {
    @Environment(\.dismiss) private var dismiss

    var body: some View {
        NavigationStack {
            List {
                Section("How to Hold Your iPhone 13 Pro") {
                    Text("Hold the phone upright (portrait) around chest or waist height, tilted slightly downward (~15°). Aiming slightly down lets LiDAR see both walls/doorways and low furniture or descending stairs.")
                    Text("For best 3D spatial sonar, wear AirPods or stereo headphones so left/right obstacles sound like they are coming from their real direction.")
                }

                Section("Eyes-Closed Gestures (Anywhere on Screen)") {
                    LabeledContent("Single Tap", value: "Describe what's ahead + open-path chime")
                    LabeledContent("Double Tap", value: "Pause / Resume")
                    LabeledContent("Swipe Left / Right", value: "Switch audio & haptic mode")
                    LabeledContent("Long Press", value: "Recalibrate floor height")
                }

                Section("Audio & Haptic Language") {
                    Text("Sonar pings stay silent when clear (> 2.3m), begin gently at 2.3m, and speed up & rise in pitch as you get closer.")
                    Text("Stop (< 0.75m): Sharp double haptic knock + rapid high ping.")
                    Text("Drop-off / Stairs Down: Urgent triple descending vibration + high-to-low warning chime.")
                    Text("Open-Path Chime (on tap): Ascending chord placed toward the clearest direction.")
                }

                Section("Safety Limitations") {
                    Text("Start slowly in a familiar room. LiDAR can miss clear glass, mirrors, very dark/matte black surfaces, thin chair legs, and hanging obstacles outside the camera's field of view. Do not rely on this prototype as a substitute for a white cane or guide dog.")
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
