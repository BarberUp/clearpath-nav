import ClearPathCore
import SwiftUI
import simd

struct ContentView: View {
    @StateObject private var coordinator = NavigationCoordinator()
    @Environment(\.scenePhase) private var scenePhase
    @State private var showGuideSheet = false
    @State private var showGeminiSettings = false
    @State private var showDropPinSheet = false
    @State private var showNavigateSheet = false
    @State private var mapScale: CGFloat = 58.0
    @State private var lastMagnification: CGFloat = 1.0

    var body: some View {
        ZStack {
            baseBackground
                .ignoresSafeArea()

            EnvironmentMapView(
                map: coordinator.mapSnapshot,
                snapshot: coordinator.snapshot,
                activeNavigation: coordinator.activeNavigation,
                headingUp: coordinator.isHeadingUpMap,
                pixelsPerMeter: mapScale
            )
            .ignoresSafeArea()

            // Full-screen eyes-closed gesture layer over the map:
            // - Single Tap: Gemini central object description
            // - Long Press: Gemini detailed movement-focused scene description
            // - Double Tap: Pause / Resume
            // - Swipe Down: Teach / correct object ahead
            // - Swipe Left/Right: Toggle Tonal/Verbal Nav when navigating, otherwise cycle feedback mode
            Color.clear
                .contentShape(Rectangle())
                .gesture(
                    MagnificationGesture()
                        .onChanged { value in
                            let delta = value / lastMagnification
                            lastMagnification = value
                            mapScale = max(24.0, min(140.0, mapScale * delta))
                        }
                        .onEnded { _ in
                            lastMagnification = 1.0
                        }
                )
                .simultaneousGesture(
                    DragGesture(minimumDistance: 45, coordinateSpace: .local)
                        .onEnded { value in
                            let dx = value.translation.width
                            let dy = value.translation.height
                            if dy > 55 && abs(dy) > abs(dx) {
                                coordinator.beginObjectCorrection()
                            } else if abs(dx) > abs(dy) {
                                if coordinator.activeNavigation != nil {
                                    coordinator.toggleNavigationAudioMode()
                                } else {
                                    coordinator.cycleFeedbackMode(forward: dx < 0)
                                }
                            }
                        }
                )
                .onLongPressGesture(minimumDuration: 0.65) {
                    coordinator.describeDetailedSceneWithGemini()
                }
                .onTapGesture(count: 2) {
                    coordinator.togglePause()
                }
                .onTapGesture(count: 1) {
                    coordinator.describeCentralObjectWithGemini()
                }
                .accessibilityElement(children: .ignore)
                .accessibilityLabel("Live Environment Map and Gemini Navigation Pad")
                .accessibilityValue(CueFormatter.describeScene(coordinator.snapshot))
                .accessibilityHint("Tap for Gemini central object description. Long press for detailed movement scene description. Double tap to pause. Swipe down to label an object. Swipe left or right to change mode.")

            // Floating HUD overlays
            VStack(spacing: 10) {
                topSwipeDownHandle

                HStack(alignment: .top, spacing: 10) {
                    topLeftHUD
                    Spacer(minLength: 6)
                    cornerRadarCard
                }

                Spacer()

                VStack(spacing: 8) {
                    if let nav = coordinator.activeNavigation {
                        activeNavigationBanner(nav)
                    } else {
                        pinNavigationQuickRow
                    }
                    lastCueBanner
                    bottomControls
                }
            }
            .padding(.horizontal, 14)
            .padding(.vertical, 8)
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
        .sheet(item: $coordinator.pendingCorrection) { pending in
            CorrectObjectSheet(pending: pending) { name, material, hardness in
                coordinator.submitObjectCorrection(
                    pending: pending,
                    name: name,
                    materialDescriptor: material,
                    hardness: hardness
                )
            }
        }
        .sheet(isPresented: $showGeminiSettings, onDismiss: {
            coordinator.refreshGeminiStatus()
        }) {
            GeminiSettingsSheet(
                client: coordinator.geminiClient,
                lastRuntimeError: coordinator.lastGeminiError
            )
        }
        .sheet(isPresented: $coordinator.isShowing3DMeshViewer, onDismiss: {
            coordinator.closeLiDARMeshViewer()
        }) {
            LiDARMeshViewerSheet(controller: coordinator.live3DController)
        }
        .sheet(isPresented: $showDropPinSheet) {
            DropPinSheet { name in
                coordinator.dropPinHere(name: name)
            }
        }
        .sheet(isPresented: $showNavigateSheet) {
            NavigateToPinSheet(
                pins: coordinator.savedPins,
                userPosXZ: coordinator.snapshot.userPositionXZ,
                onSelect: { pin in
                    coordinator.startNavigation(to: pin)
                },
                onDelete: { id in
                    coordinator.deletePin(id: id)
                },
                onDropNewPin: {
                    showNavigateSheet = false
                    DispatchQueue.main.asyncAfter(deadline: .now() + 0.25) {
                        showDropPinSheet = true
                    }
                }
            )
        }
        .sheet(isPresented: $showGuideSheet) {
            EyesClosedGuideSheet(
                onPreviewTone: { hardness, azimuth in
                    coordinator.previewTone(hardness: hardness, azimuthRadians: azimuth)
                }
            )
        }
    }

    private var baseBackground: Color {
        if coordinator.snapshot.dropOff == .confirmed && !coordinator.isPaused {
            return Color(red: 0.25, green: 0.03, blue: 0.05)
        }
        return Color(red: 0.04, green: 0.06, blue: 0.09)
    }

    private var topSwipeDownHandle: some View {
        Button {
            coordinator.beginObjectCorrection()
        } label: {
            HStack(spacing: 6) {
                Image(systemName: "chevron.compact.down")
                Text("Swipe down to label object ahead")
                    .font(.caption.weight(.semibold))
            }
            .foregroundStyle(.white.opacity(0.85))
            .padding(.horizontal, 14)
            .padding(.vertical, 6)
            .background(.ultraThinMaterial, in: Capsule())
        }
        .accessibilityLabel("Label or correct object ahead")
    }

    private var topLeftHUD: some View {
        let center = coordinator.snapshot.sectors[Sector.center.rawValue]
        return VStack(alignment: .leading, spacing: 5) {
            if !coordinator.hardwareSupported {
                Text("No LiDAR")
                    .font(.title3.bold())
                    .foregroundStyle(.red)
            } else if coordinator.isPaused {
                Text("PAUSED")
                    .font(.title2.bold())
                    .foregroundStyle(.white.opacity(0.75))
            } else if coordinator.snapshot.stairsState == .stairsDownAhead {
                Label("STAIRS DOWN", systemImage: "figure.stairs")
                    .font(.title3.weight(.heavy))
                    .foregroundStyle(.red)
            } else if coordinator.snapshot.stairsState == .stairsUpAhead {
                Label("STAIRS UP", systemImage: "figure.stairs")
                    .font(.title3.weight(.heavy))
                    .foregroundStyle(.mint)
            } else if coordinator.snapshot.stairsState == .stairsAhead {
                Label("STAIRS AHEAD", systemImage: "figure.stairs")
                    .font(.title3.weight(.heavy))
                    .foregroundStyle(.mint)
            } else if coordinator.snapshot.glassHazard == .mirror {
                Label("MIRROR AHEAD", systemImage: "rectangle.portrait.on.rectangle.portrait")
                    .font(.title3.weight(.heavy))
                    .foregroundStyle(.cyan)
            } else if coordinator.snapshot.glassHazard == .windowOrGlass {
                Label("GLASS / WINDOW", systemImage: "window.vertical.closed")
                    .font(.title3.weight(.heavy))
                    .foregroundStyle(.cyan)
            } else if coordinator.snapshot.dropOff == .confirmed {
                Text("DROP-OFF")
                    .font(.title2.weight(.heavy))
                    .foregroundStyle(.red)
            } else {
                HStack(alignment: .firstTextBaseline, spacing: 6) {
                    Text(distanceDisplay(center.distanceMeters))
                        .font(.system(size: 32, weight: .bold, design: .rounded).monospacedDigit())
                        .foregroundStyle(colorFor(reading: center))
                    hardnessBadge(center)
                }

                Text(center.proximity == .clear
                     ? "Clear ahead"
                     : center.qualitativeDescription.prefix(1).uppercased() + center.qualitativeDescription.dropFirst())
                    .font(.subheadline.weight(.semibold))
                    .foregroundStyle(.white)
                    .lineLimit(2)
            }

            Text(coordinator.statusBanner)
                .font(.caption2)
                .foregroundStyle(.white.opacity(0.72))
                .lineLimit(1)

            let altStr = String(format: "%+.1fm", coordinator.snapshot.relativeAltitudeMeters)
            Text("Alt \(altStr) · Fl \(coordinator.snapshot.floorLevel) · \(coordinator.mapSnapshot.objects.count) pins")
                .font(.caption2.monospacedDigit())
                .foregroundStyle(.mint.opacity(0.85))
        }
        .padding(11)
        .frame(maxWidth: 215, alignment: .leading)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 14))
    }

    private var cornerRadarCard: some View {
        VStack(spacing: 2) {
            RadarView(snapshot: coordinator.snapshot, isPaused: coordinator.isPaused)
                .frame(width: 138, height: 108)
            HStack(spacing: 4) {
                ForEach([Sector.left, Sector.center, Sector.right]) { sec in
                    let r = coordinator.snapshot.sectors[sec.rawValue]
                    Text(r.distanceMeters >= 4.0 ? "4+" : String(format: "%.1f", r.distanceMeters))
                        .font(.system(size: 10, weight: .bold, design: .monospaced))
                        .foregroundStyle(colorFor(reading: r))
                        .frame(maxWidth: .infinity)
                }
            }
            .padding(.horizontal, 6)
            .padding(.bottom, 5)
        }
        .frame(width: 144)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 14))
        .overlay(
            RoundedRectangle(cornerRadius: 14)
                .stroke(Color.white.opacity(0.16), lineWidth: 1)
        )
    }

    @ViewBuilder
    private func hardnessBadge(_ reading: SectorReading) -> some View {
        if reading.isUserCorrected {
            Text("★")
                .font(.caption.bold())
                .padding(.horizontal, 6)
                .padding(.vertical, 2)
                .background(Color.yellow.opacity(0.28), in: Capsule())
                .foregroundStyle(.yellow)
        } else if reading.proximity != .clear {
            switch reading.hardness {
            case .person:
                Text("PERSON")
                    .font(.system(size: 10, weight: .bold))
                    .padding(.horizontal, 6)
                    .padding(.vertical, 2)
                    .background(Color.cyan.opacity(0.28), in: Capsule())
                    .foregroundStyle(.cyan)
            case .soft:
                Text("SOFT")
                    .font(.system(size: 10, weight: .bold))
                    .padding(.horizontal, 6)
                    .padding(.vertical, 2)
                    .background(Color.purple.opacity(0.35), in: Capsule())
                    .foregroundStyle(.purple)
            case .hard:
                Text("HARD")
                    .font(.system(size: 10, weight: .bold))
                    .padding(.horizontal, 6)
                    .padding(.vertical, 2)
                    .background(Color.orange.opacity(0.30), in: Capsule())
                    .foregroundStyle(.orange)
            case .unknown:
                EmptyView()
            }
        }
    }

    private var pinNavigationQuickRow: some View {
        HStack(spacing: 8) {
            Button {
                showDropPinSheet = true
            } label: {
                Label("Drop Pin", systemImage: "mappin.and.ellipse")
                    .font(.caption.weight(.bold))
                    .frame(maxWidth: .infinity)
                    .padding(.vertical, 10)
                    .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 12))
                    .foregroundStyle(.pink)
            }

            Button {
                showNavigateSheet = true
            } label: {
                Label(
                    coordinator.savedPins.isEmpty ? "Navigate" : "Navigate (\(coordinator.savedPins.count))",
                    systemImage: "location.north.line.fill"
                )
                .font(.caption.weight(.bold))
                .frame(maxWidth: .infinity)
                .padding(.vertical, 10)
                .background(
                    coordinator.savedPins.isEmpty ? Color.white.opacity(0.10) : Color.cyan.opacity(0.88),
                    in: RoundedRectangle(cornerRadius: 12)
                )
                .foregroundStyle(coordinator.savedPins.isEmpty ? .white.opacity(0.75) : .black)
            }
        }
    }

    private func activeNavigationBanner(_ nav: ActiveNavigationState) -> some View {
        let deg = Int((nav.headingErrorRadians * 180.0 / .pi).rounded())
        let headingText: String
        if nav.isOnHeading {
            headingText = "ON HEADING"
        } else if deg < 0 {
            headingText = "TURN LEFT \(abs(deg))°"
        } else {
            headingText = "TURN RIGHT \(deg)°"
        }

        return HStack(spacing: 10) {
            VStack(alignment: .leading, spacing: 2) {
                HStack(spacing: 6) {
                    Image(systemName: "location.north.fill")
                        .rotationEffect(.radians(Double(nav.headingErrorRadians)))
                        .foregroundStyle(nav.isOnHeading ? .green : .cyan)
                    Text("\(nav.destination.name) · \(String(format: "%.1fm", nav.remainingDistanceMeters))")
                        .font(.subheadline.bold())
                        .foregroundStyle(.white)
                }
                Text("\(headingText) · \(coordinator.navigationAudioMode.displayName) (swipe L/R)")
                    .font(.caption2.weight(.semibold))
                    .foregroundStyle(nav.isOnHeading ? .green : .cyan)

                if nav.upcomingStairs != .none {
                    Text(upcomingStairsLabel(nav.upcomingStairs))
                        .font(.caption2.weight(.heavy))
                        .foregroundStyle(.yellow)
                }
            }
            Spacer()
            Button {
                coordinator.stopNavigation()
            } label: {
                Text("Stop")
                    .font(.caption.weight(.bold))
                    .padding(.horizontal, 12)
                    .padding(.vertical, 7)
                    .background(Color.red.opacity(0.85), in: Capsule())
                    .foregroundStyle(.white)
            }
        }
        .padding(.horizontal, 12)
        .padding(.vertical, 10)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 14))
        .overlay(
            RoundedRectangle(cornerRadius: 14)
                .stroke(nav.isOnHeading ? Color.green.opacity(0.65) : Color.cyan.opacity(0.65), lineWidth: 1.5)
        )
    }

    private var lastCueBanner: some View {
        HStack(spacing: 8) {
            if coordinator.isQueryingGemini {
                ProgressView()
                    .tint(.cyan)
                    .scaleEffect(0.8)
            } else {
                Image(systemName: coordinator.isHeadphonesConnected ? "airpodspro" : "speaker.wave.2.fill")
                    .foregroundStyle(.cyan)
            }
            Text(coordinator.lastSpokenCue)
                .font(.caption)
                .foregroundStyle(.white.opacity(0.92))
                .lineLimit(3)
            Spacer()
            Button {
                showGuideSheet = true
            } label: {
                Image(systemName: "questionmark.circle.fill")
                    .font(.title3)
                    .foregroundStyle(.white.opacity(0.85))
            }
            .accessibilityLabel("Guide and tone tester")
        }
        .padding(.horizontal, 12)
        .padding(.vertical, 8)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 12))
    }

    private var bottomControls: some View {
        HStack(spacing: 8) {
            Button {
                coordinator.cycleFeedbackMode(forward: true)
            } label: {
                Label(coordinator.feedbackMode.displayName, systemImage: "waveform")
                    .font(.caption.weight(.semibold))
                    .lineLimit(1)
                    .frame(maxWidth: .infinity)
                    .padding(.vertical, 12)
                    .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 12))
                    .foregroundStyle(.white)
            }

            Button {
                coordinator.openLiDARMeshViewer()
            } label: {
                Image(systemName: "cube.transparent.fill")
                    .font(.subheadline.weight(.semibold))
                    .padding(.horizontal, 12)
                    .padding(.vertical, 12)
                    .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 12))
                    .foregroundStyle(.white)
            }
            .accessibilityLabel("View 3D LiDAR model")

            Button {
                showGeminiSettings = true
            } label: {
                Image(systemName: "sparkles")
                    .font(.subheadline.weight(.bold))
                    .padding(.horizontal, 13)
                    .padding(.vertical, 12)
                    .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 12))
                    .foregroundStyle(coordinator.geminiConfigured ? .cyan : .yellow)
            }
            .accessibilityLabel(coordinator.geminiConfigured ? "Gemini AI Settings (Connected)" : "Set up Gemini API Key")

            Menu {
                Button {
                    coordinator.isHeadingUpMap.toggle()
                } label: {
                    Label(
                        coordinator.isHeadingUpMap ? "Switch to North-Up Map" : "Switch to Heading-Up Map",
                        systemImage: "safari"
                    )
                }
                Button {
                    coordinator.recalibrateFloor()
                } label: {
                    Label("Recalibrate Floor Height", systemImage: "level")
                }
                Button {
                    coordinator.saveEnvironmentMap()
                } label: {
                    Label("Save House Map", systemImage: "square.and.arrow.down")
                }
                Button {
                    coordinator.loadSavedEnvironmentMap()
                } label: {
                    Label("Load Saved Map", systemImage: "folder")
                }
                Button(role: .destructive) {
                    coordinator.clearEnvironmentMap()
                } label: {
                    Label("Clear Map", systemImage: "trash")
                }
            } label: {
                Image(systemName: "map.fill")
                    .font(.subheadline.weight(.semibold))
                    .padding(.horizontal, 13)
                    .padding(.vertical, 12)
                    .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 12))
                    .foregroundStyle(.mint)
            }
            .accessibilityLabel("Map and floor options")

            Button {
                coordinator.togglePause()
            } label: {
                Label(coordinator.isPaused ? "Go" : "Pause",
                      systemImage: coordinator.isPaused ? "play.fill" : "pause.fill")
                    .font(.caption.weight(.bold))
                    .padding(.horizontal, 14)
                    .padding(.vertical, 12)
                    .background(coordinator.isPaused ? Color.green : Color.orange, in: RoundedRectangle(cornerRadius: 12))
                    .foregroundStyle(.black)
            }
        }
    }

    private func upcomingStairsLabel(_ state: UpcomingRouteStairs) -> String {
        switch state {
        case .none: return ""
        case .goingUp(let d): return "STAIRS UP in \(String(format: "%.1fm", d))"
        case .goingDown(let d): return "STAIRS DOWN in \(String(format: "%.1fm", d))"
        case .currentlyOnStairsUp: return "ON STAIRS (GOING UP)"
        case .currentlyOnStairsDown: return "ON STAIRS (GOING DOWN)"
        }
    }

    private func distanceDisplay(_ meters: Float) -> String {
        if meters >= 4.0 { return "4.0m+" }
        return String(format: "%.1fm", meters)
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

private struct DropPinSheet: View {
    @Environment(\.dismiss) private var dismiss
    let onDrop: (String) -> Void

    @State private var pinName: String = ""
    @FocusState private var isFocused: Bool

    private let quickNames = ["Kitchen", "Bedroom", "Living Room", "Front Door", "Bathroom", "Desk", "Couch", "Stairs"]

    var body: some View {
        NavigationStack {
            Form {
                Section("Drop Pin at Your Current Location") {
                    TextField("Pin name (e.g. Kitchen, Front Door)", text: $pinName)
                        .focused($isFocused)
                        .submitLabel(.done)
                        .onSubmit { saveAndDismiss() }
                }

                Section("Quick Labels") {
                    ScrollView(.horizontal, showsIndicators: false) {
                        HStack(spacing: 8) {
                            ForEach(quickNames, id: \.self) { label in
                                Button {
                                    onDrop(label)
                                    dismiss()
                                } label: {
                                    Text(label)
                                        .font(.caption.weight(.semibold))
                                        .padding(.horizontal, 12)
                                        .padding(.vertical, 7)
                                        .background(Color.pink.opacity(0.25), in: Capsule())
                                        .foregroundStyle(.pink)
                                }
                                .buttonStyle(.plain)
                            }
                        }
                        .padding(.vertical, 4)
                    }
                }
            }
            .navigationTitle("Drop Pin")
            .toolbar {
                ToolbarItem(placement: .cancellationAction) {
                    Button("Cancel") { dismiss() }
                }
                ToolbarItem(placement: .confirmationAction) {
                    Button("Drop") { saveAndDismiss() }
                        .disabled(pinName.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty)
                }
            }
            .onAppear {
                DispatchQueue.main.asyncAfter(deadline: .now() + 0.25) {
                    isFocused = true
                }
            }
        }
    }

    private func saveAndDismiss() {
        let trimmed = pinName.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmed.isEmpty else { return }
        onDrop(trimmed)
        dismiss()
    }
}

private struct NavigateToPinSheet: View {
    @Environment(\.dismiss) private var dismiss
    let pins: [SavedPin]
    let userPosXZ: SIMD2<Float>
    let onSelect: (SavedPin) -> Void
    let onDelete: (UUID) -> Void
    let onDropNewPin: () -> Void

    var body: some View {
        NavigationStack {
            List {
                if pins.isEmpty {
                    Section {
                        Text("No pins dropped yet. Walk to a room or landmark and tap Drop Pin, then walk somewhere else and navigate back to it!")
                            .font(.subheadline)
                            .foregroundStyle(.secondary)
                        Button {
                            onDropNewPin()
                        } label: {
                            Label("Drop a Pin Here", systemImage: "mappin.and.ellipse")
                                .foregroundStyle(.pink)
                        }
                    }
                } else {
                    Section("Choose Destination") {
                        ForEach(pins) { pin in
                            let dist = simd_distance(userPosXZ, pin.positionXZ)
                            Button {
                                onSelect(pin)
                                dismiss()
                            } label: {
                                HStack {
                                    Image(systemName: "mappin.circle.fill")
                                        .foregroundStyle(.pink)
                                    VStack(alignment: .leading, spacing: 2) {
                                        Text(pin.name)
                                            .font(.headline)
                                            .foregroundStyle(.primary)
                                        Text("\(String(format: "%.1fm", dist)) away · Floor \(pin.floor)")
                                            .font(.caption)
                                            .foregroundStyle(.secondary)
                                    }
                                    Spacer()
                                    Image(systemName: "chevron.right")
                                        .font(.caption)
                                        .foregroundStyle(.secondary)
                                }
                            }
                            .swipeActions {
                                Button(role: .destructive) {
                                    onDelete(pin.id)
                                } label: {
                                    Label("Delete", systemImage: "trash")
                                }
                            }
                        }
                    }

                    Section("Audio Modes While Navigating") {
                        Text("Swipe Left or Right anytime during navigation to toggle between:")
                            .font(.footnote)
                            .foregroundStyle(.secondary)
                        LabeledContent("Tonal Beacon", value: "Silent on heading; louder off heading")
                        LabeledContent("Verbal Nav", value: "Spoken turn-by-turn cues")
                    }
                }
            }
            .navigationTitle("Audio Navigation")
            .toolbar {
                ToolbarItem(placement: .cancellationAction) {
                    Button("Close") { dismiss() }
                }
                ToolbarItem(placement: .primaryAction) {
                    Button {
                        onDropNewPin()
                    } label: {
                        Image(systemName: "plus")
                    }
                }
            }
        }
    }
}

private struct GeminiSettingsSheet: View {
    @Environment(\.dismiss) private var dismiss
    let client: GeminiVisionClient
    let lastRuntimeError: String

    @State private var apiKeyText: String
    @State private var modelText: String
    @State private var testStatus: String = ""
    @State private var isTesting: Bool = false

    private let modelPresets = [
        "gemini-2.5-flash-lite",
        "gemini-3.5-flash-lite",
        "gemini-2.5-flash",
        "gemini-3.6-flash",
        "gemini-2.0-flash-lite"
    ]

    init(client: GeminiVisionClient, lastRuntimeError: String) {
        self.client = client
        self.lastRuntimeError = lastRuntimeError
        _apiKeyText = State(initialValue: client.apiKey)
        _modelText = State(initialValue: client.selectedModel)
    }

    var body: some View {
        NavigationStack {
            Form {
                Section("Google Gemini API Key") {
                    SecureField("Paste AIza... key from aistudio.google.com", text: $apiKeyText)
                        .textInputAutocapitalization(.never)
                        .autocorrectionDisabled()

                    Text("Stored securely in your iPhone's Keychain (persists across Sideloadly updates). Get a key at aistudio.google.com/apikey.")
                        .font(.footnote)
                        .foregroundStyle(.secondary)
                }

                Section("Vision Model (Auto-Falls Back If Needed)") {
                    TextField("Model ID", text: $modelText)
                        .textInputAutocapitalization(.never)
                        .autocorrectionDisabled()

                    ScrollView(.horizontal, showsIndicators: false) {
                        HStack(spacing: 8) {
                            ForEach(modelPresets, id: \.self) { preset in
                                Button {
                                    modelText = preset
                                } label: {
                                    Text(preset)
                                        .font(.caption2.monospaced())
                                        .padding(.horizontal, 10)
                                        .padding(.vertical, 6)
                                        .background(modelText == preset ? Color.cyan : Color.white.opacity(0.12), in: Capsule())
                                        .foregroundStyle(modelText == preset ? .black : .white)
                                }
                                .buttonStyle(.plain)
                            }
                        }
                        .padding(.vertical, 4)
                    }
                }

                Section("Verify Connection") {
                    Button {
                        saveFields()
                        runTest()
                    } label: {
                        HStack {
                            if isTesting {
                                ProgressView()
                                    .padding(.trailing, 4)
                            }
                            Text(isTesting ? "Testing Gemini..." : "Test Connection & Auto-Select Model")
                        }
                    }
                    .disabled(apiKeyText.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty || isTesting)

                    if !testStatus.isEmpty {
                        Text(testStatus)
                            .font(.footnote)
                            .foregroundStyle(testStatus.hasPrefix("Connected") ? .green : .orange)
                    } else if !lastRuntimeError.isEmpty {
                        Text("Last tap error: \(lastRuntimeError)")
                            .font(.footnote)
                            .foregroundStyle(.orange)
                    }
                }

                Section("How Gemini Gestures Work") {
                    LabeledContent("Single Tap", value: "Central object + updates map")
                    LabeledContent("Long Press", value: "Detailed movement scene")
                }
            }
            .navigationTitle("Gemini Vision")
            .toolbar {
                ToolbarItem(placement: .cancellationAction) {
                    Button("Cancel") { dismiss() }
                }
                ToolbarItem(placement: .confirmationAction) {
                    Button("Save") {
                        saveFields()
                        dismiss()
                    }
                }
            }
        }
    }

    private func saveFields() {
        client.apiKey = apiKeyText
        client.selectedModel = modelText
    }

    private func runTest() {
        isTesting = true
        testStatus = ""
        Task {
            do {
                let result = try await client.testConnection()
                await MainActor.run {
                    modelText = client.selectedModel
                    testStatus = result
                    isTesting = false
                }
            } catch {
                await MainActor.run {
                    testStatus = error.localizedDescription
                    isTesting = false
                }
            }
        }
    }
}

private struct CorrectObjectSheet: View {
    @Environment(\.dismiss) private var dismiss
    let pending: PendingObjectCorrection
    let onSave: (String, String?, SurfaceHardness) -> Void

    @State private var objectName: String
    @State private var hardness: SurfaceHardness
    @State private var selectedMaterial: String = ""
    @FocusState private var isNameFocused: Bool

    private let quickMaterials = ["", "wooden", "metal", "glass", "fabric", "plush", "plastic", "stone"]

    init(
        pending: PendingObjectCorrection,
        onSave: @escaping (String, String?, SurfaceHardness) -> Void
    ) {
        self.pending = pending
        self.onSave = onSave
        _objectName = State(initialValue: pending.initialName)
        _hardness = State(initialValue: pending.initialHardness)
    }

    var body: some View {
        NavigationStack {
            Form {
                Section("Detected Ahead") {
                    Text(pending.currentDescription)
                        .foregroundStyle(.secondary)
                }

                Section("Teach ClearPath What This Is") {
                    TextField("e.g. couch, front door, shoe rack, dog", text: $objectName)
                        .focused($isNameFocused)
                        .textInputAutocapitalization(.never)
                        .submitLabel(.done)
                        .onChange(of: objectName) { newValue in
                            let inferred = VisionObjectRecognizer.inferHardness(fromUserText: newValue)
                            if !newValue.trimmingCharacters(in: .whitespaces).isEmpty {
                                hardness = inferred
                            }
                        }
                        .onSubmit {
                            saveAndDismiss()
                        }

                    Picker("Tone / Feel", selection: $hardness) {
                        Text("Hard").tag(SurfaceHardness.hard)
                        Text("Soft").tag(SurfaceHardness.soft)
                        Text("Person").tag(SurfaceHardness.person)
                    }
                    .pickerStyle(.segmented)
                }

                Section("Optional Material Description") {
                    ScrollView(.horizontal, showsIndicators: false) {
                        HStack(spacing: 8) {
                            ForEach(quickMaterials, id: \.self) { mat in
                                Button {
                                    selectedMaterial = mat
                                } label: {
                                    Text(mat.isEmpty ? "None" : mat.capitalized)
                                        .font(.caption.weight(.semibold))
                                        .padding(.horizontal, 10)
                                        .padding(.vertical, 6)
                                        .background(
                                            selectedMaterial == mat ? Color.cyan : Color.white.opacity(0.12),
                                            in: Capsule()
                                        )
                                        .foregroundStyle(selectedMaterial == mat ? .black : .white)
                                }
                                .buttonStyle(.plain)
                            }
                        }
                        .padding(.vertical, 4)
                    }
                }

                Section {
                    Text("ClearPath remembers this object both at its 3D location on your house map and visually, so next time you face it (even from another angle), it will identify it accurately.")
                        .font(.footnote)
                        .foregroundStyle(.secondary)
                }
            }
            .navigationTitle("Label Object Ahead")
            .toolbar {
                ToolbarItem(placement: .cancellationAction) {
                    Button("Cancel") { dismiss() }
                }
                ToolbarItem(placement: .confirmationAction) {
                    Button("Save") { saveAndDismiss() }
                        .disabled(objectName.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty)
                }
            }
            .onAppear {
                DispatchQueue.main.asyncAfter(deadline: .now() + 0.25) {
                    isNameFocused = true
                }
            }
        }
    }

    private func saveAndDismiss() {
        let trimmed = objectName.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmed.isEmpty else { return }
        onSave(trimmed, selectedMaterial.isEmpty ? nil : selectedMaterial, hardness)
        dismiss()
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
                        Label("Hard Object (Left Ear) — Resonant sweep", systemImage: "square.fill")
                            .foregroundStyle(.orange)
                    }
                    Button {
                        onPreviewTone(.soft, 0.55)
                    } label: {
                        Label("Soft Object (Right Ear) — Warm low sine", systemImage: "cloud.fill")
                            .foregroundStyle(.purple)
                    }
                    Button {
                        onPreviewTone(.person, 0.0)
                    } label: {
                        Label("Person (Center) — Warm shimmering fifth", systemImage: "figure.stand")
                            .foregroundStyle(.cyan)
                    }
                }

                Section("Continuous 3D Spatial Tone") {
                    Text("When clear (> 2.6m), the tone fades silent. As an object approaches, the continuous tone smoothly rises from low & quiet (~120 Hz) to high & loud (~750 Hz). Soft items sound like a pure warm sine, hard objects have a brighter resonant sheen, and people play a warm shimmering fifth.")
                    Text("Stairs Up plays a gentle rising 3-note arpeggio; Stairs Down plays a descending 3-note chime.")
                }

                Section("Gestures") {
                    LabeledContent("Single Tap", value: "Gemini central object + map update")
                    LabeledContent("Long Press", value: "Gemini detailed movement briefing")
                    LabeledContent("Double Tap", value: "Pause / Resume")
                    LabeledContent("Swipe Down", value: "Label / correct object ahead")
                    LabeledContent("Swipe Left / Right", value: "Switch feedback mode")
                    LabeledContent("Pinch", value: "Zoom live 2D house map")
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
