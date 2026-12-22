import ClearPathCore
import Foundation

struct GeminiObjectResult: Sendable {
    let spokenDescription: String
    let shortLabel: String?
    let hardness: SurfaceHardness?
}

enum GeminiError: LocalizedError {
    case missingAPIKey
    case invalidResponse(detail: String)
    case apiError(statusCode: Int, message: String)

    var errorDescription: String? {
        switch self {
        case .missingAPIKey:
            return "No Gemini API key configured."
        case .invalidResponse(let detail):
            return "Invalid Gemini response: \(detail)"
        case .apiError(let code, let message):
            return "Gemini error (\(code)): \(message)"
        }
    }
}

/// Lightweight native URLSession client for Google Gemini Vision (`generativelanguage.googleapis.com`).
/// - Disables thinking (`thinkingBudget: 0`) where supported for sub-second latency and retries cleanly without it if unsupported.
/// - Filters out internal `"thought": true` parts so only final spoken answers are read aloud.
/// - Automatically falls back across active Flash models / discovers available Flash models on 404.
final class GeminiVisionClient {
    static let defaultModel = "gemini-2.5-flash"
    static let fallbackModels = [
        "gemini-2.5-flash",
        "gemini-3.6-flash",
        "gemini-3.8-flash",
        "gemini-2.0-flash"
    ]

    private let modelDefaultsKey = "clearpath_gemini_model"
    private let session: URLSession

    init() {
        let config = URLSessionConfiguration.default
        config.timeoutIntervalForRequest = 18
        config.timeoutIntervalForResource = 25
        self.session = URLSession(configuration: config)
    }

    var apiKey: String {
        get { KeychainHelper.loadGeminiAPIKey() }
        set { KeychainHelper.saveGeminiAPIKey(newValue) }
    }

    var selectedModel: String {
        get {
            let stored = UserDefaults.standard.string(forKey: modelDefaultsKey)?.trimmingCharacters(in: .whitespacesAndNewlines)
            return (stored?.isEmpty == false) ? stored! : Self.defaultModel
        }
        set {
            let trimmed = newValue.trimmingCharacters(in: .whitespacesAndNewlines)
            UserDefaults.standard.set(trimmed.isEmpty ? Self.defaultModel : trimmed, forKey: modelDefaultsKey)
        }
    }

    var hasAPIKey: Bool {
        !apiKey.isEmpty
    }

    /// Single-Tap mode: concise vivid description of the central object + structured label & hardness.
    func describeCentralObject(
        jpegData: Data,
        snapshot: SpatialSnapshot
    ) async throws -> GeminiObjectResult {
        let key = apiKey
        guard !key.isEmpty else { throw GeminiError.missingAPIKey }

        let center = snapshot.sectors[Sector.center.rawValue]
        let left = snapshot.sectors[Sector.left.rawValue]
        let right = snapshot.sectors[Sector.right.rawValue]

        let lidarContext = """
        LiDAR measurements (meters):
        - Center object straight ahead: \(formatDist(center.distanceMeters))
        - Left: \(formatDist(left.distanceMeters))
        - Right: \(formatDist(right.distanceMeters))
        - Stairs state: \(stairsText(snapshot.stairsState))
        """

        let prompt = """
        You are an eyes-closed accessibility assistant for a user holding an iPhone upright.
        Focus specifically on the single main object or surface in the CENTER of the photo.
        \(lidarContext)

        Return ONLY valid JSON with these exact keys:
        {
          "spoken": "One crisp, vivid spoken sentence (max 20 words) describing the central object, its material/texture (wooden, soft fabric, glass, metal, etc.), and its LiDAR distance if closer than 4 meters. No markdown, no 'I see'.",
          "label": "Short 1-3 word lowercase object name for a floorplan pin (e.g. 'fabric couch', 'wooden desk', 'closed door', 'potted plant', 'person').",
          "hardness": "One of: hard, soft, person"
        }
        """

        let rawText = try await generateWithFallback(
            apiKey: key,
            prompt: prompt,
            jpegData: jpegData,
            jsonMode: true,
            maxOutputTokens: 1024
        )

        if let parsed = parseObjectJSON(rawText) {
            return parsed
        }
        let cleaned = rawText
            .replacingOccurrences(of: "```json", with: "")
            .replacingOccurrences(of: "```", with: "")
            .trimmingCharacters(in: .whitespacesAndNewlines)
        return GeminiObjectResult(spokenDescription: cleaned, shortLabel: nil, hardness: nil)
    }

    /// Long-Press mode: detailed movement-focused description emphasizing hallways, doors, obstacles, and prominent smaller items.
    func describeSceneForMovement(
        jpegData: Data,
        snapshot: SpatialSnapshot
    ) async throws -> String {
        let key = apiKey
        guard !key.isEmpty else { throw GeminiError.missingAPIKey }

        let fl = snapshot.sectors[Sector.farLeft.rawValue]
        let l = snapshot.sectors[Sector.left.rawValue]
        let c = snapshot.sectors[Sector.center.rawValue]
        let r = snapshot.sectors[Sector.right.rawValue]
        let fr = snapshot.sectors[Sector.farRight.rawValue]

        let openHint: String
        if let az = snapshot.clearestHeadingAzimuthRadians {
            openHint = "\(CueFormatter.directionPhrase(azimuthRadians: az)) (\(formatDist(snapshot.clearestHeadingDistanceMeters)))"
        } else {
            openHint = "unknown"
        }

        let lidarContext = """
        Live LiDAR sensor readings:
        - Far Left: \(formatDist(fl.distanceMeters)), Left: \(formatDist(l.distanceMeters)), Center: \(formatDist(c.distanceMeters)), Right: \(formatDist(r.distanceMeters)), Far Right: \(formatDist(fr.distanceMeters))
        - Clearest LiDAR open heading: \(openHint)
        - Stairs / drop-off: \(stairsText(snapshot.stairsState))
        """

        let prompt = """
        You are an eyes-closed mobility and spatial orientation guide for a user walking with an iPhone.
        Give a clear, calm spoken overview in 3 to 5 concise sentences (plain English prose, NO bullet points, NO markdown, NO preamble like "Sure").
        \(lidarContext)

        Prioritize movement in this exact order:
        1. Walkable routes: clearly state where hallways, open paths, doorways (note whether open or closed), or stairs are, and which way is clearest to move.
        2. Main obstacles: describe furniture, walls, counters, or people to the left, center, and right using the LiDAR distances.
        3. Prominent smaller objects: briefly mention notable smaller items that matter for walking or orientation (such as bags, shoes, cables, floor rugs, chairs, lamps, pets, or notable items on nearby surfaces).
        """

        let text = try await generateWithFallback(
            apiKey: key,
            prompt: prompt,
            jpegData: jpegData,
            jsonMode: false,
            maxOutputTokens: 1024
        )

        return text
            .replacingOccurrences(of: "*", with: "")
            .replacingOccurrences(of: "#", with: "")
            .trimmingCharacters(in: .whitespacesAndNewlines)
    }

    func testConnection() async throws -> String {
        let key = apiKey
        guard !key.isEmpty else { throw GeminiError.missingAPIKey }

        let response = try await generateWithFallback(
            apiKey: key,
            prompt: "Reply with just the two words: Gemini ready.",
            jpegData: nil,
            jsonMode: false,
            maxOutputTokens: 256
        )
        return "Connected (\(selectedModel)): \(response.trimmingCharacters(in: .whitespacesAndNewlines))"
    }

    private func generateWithFallback(
        apiKey: String,
        prompt: String,
        jpegData: Data?,
        jsonMode: Bool,
        maxOutputTokens: Int
    ) async throws -> String {
        var candidates = [selectedModel]
        for model in Self.fallbackModels where !candidates.contains(model) {
            candidates.append(model)
        }

        var lastError: Error = GeminiError.invalidResponse(detail: "No response received")

        for model in candidates {
            do {
                let text = try await callWithThinkingRetry(
                    model: model,
                    apiKey: apiKey,
                    prompt: prompt,
                    jpegData: jpegData,
                    jsonMode: jsonMode,
                    maxOutputTokens: maxOutputTokens
                )
                if model != selectedModel {
                    selectedModel = model
                }
                return text
            } catch let err as GeminiError {
                lastError = err
                if case .apiError(let code, let msg) = err {
                    let lower = msg.lowercased()
                    // Try next model if this model ID isn't found or isn't supported for this key.
                    if code == 404 || lower.contains("not found") || lower.contains("not supported") {
                        continue
                    }
                }
                throw err
            } catch {
                lastError = error
                throw error
            }
        }

        // Last resort: query /v1beta/models to auto-discover an active flash model for this API key.
        if let discovered = try? await discoverAvailableFlashModel(apiKey: apiKey) {
            selectedModel = discovered
            return try await callWithThinkingRetry(
                model: discovered,
                apiKey: apiKey,
                prompt: prompt,
                jpegData: jpegData,
                jsonMode: jsonMode,
                maxOutputTokens: maxOutputTokens
            )
        }

        throw lastError
    }

    /// Tries disabling thinking first (`thinkingBudget: 0`) for fast sub-second latency;
    /// if the model rejects `thinkingConfig` with HTTP 400, immediately retries without it.
    private func callWithThinkingRetry(
        model: String,
        apiKey: String,
        prompt: String,
        jpegData: Data?,
        jsonMode: Bool,
        maxOutputTokens: Int
    ) async throws -> String {
        do {
            return try await callGenerateContent(
                model: model,
                apiKey: apiKey,
                prompt: prompt,
                jpegData: jpegData,
                jsonMode: jsonMode,
                maxOutputTokens: maxOutputTokens,
                disableThinking: true
            )
        } catch let err as GeminiError {
            if case .apiError(let code, let msg) = err,
               code == 400,
               msg.lowercased().contains("think") {
                return try await callGenerateContent(
                    model: model,
                    apiKey: apiKey,
                    prompt: prompt,
                    jpegData: jpegData,
                    jsonMode: jsonMode,
                    maxOutputTokens: max(1024, maxOutputTokens),
                    disableThinking: false
                )
            }
            throw err
        }
    }

    private func callGenerateContent(
        model: String,
        apiKey: String,
        prompt: String,
        jpegData: Data?,
        jsonMode: Bool,
        maxOutputTokens: Int,
        disableThinking: Bool
    ) async throws -> String {
        let cleanModel = model.hasPrefix("models/") ? String(model.dropFirst(7)) : model
        guard let url = URL(string: "https://generativelanguage.googleapis.com/v1beta/models/\(cleanModel):generateContent?key=\(apiKey)") else {
            throw GeminiError.invalidResponse(detail: "Bad URL")
        }

        var parts: [[String: Any]] = [["text": prompt]]
        if let jpegData {
            parts.append([
                "inline_data": [
                    "mime_type": "image/jpeg",
                    "data": jpegData.base64EncodedString()
                ]
            ])
        }

        var generationConfig: [String: Any] = [
            "temperature": 0.25,
            "maxOutputTokens": maxOutputTokens
        ]
        if jsonMode {
            generationConfig["responseMimeType"] = "application/json"
        }
        if disableThinking {
            generationConfig["thinkingConfig"] = ["thinkingBudget": 0]
        }

        let payload: [String: Any] = [
            "contents": [["parts": parts]],
            "generationConfig": generationConfig
        ]

        var request = URLRequest(url: url)
        request.httpMethod = "POST"
        request.setValue("application/json", forHTTPHeaderField: "Content-Type")
        request.httpBody = try JSONSerialization.data(withJSONObject: payload)

        let (data, response) = try await session.data(for: request)
        guard let http = response as? HTTPURLResponse else {
            throw GeminiError.invalidResponse(detail: "Non-HTTP response")
        }

        guard (200 ..< 300).contains(http.statusCode) else {
            let errMsg = extractErrorMessage(from: data) ?? HTTPURLResponse.localizedString(forStatusCode: http.statusCode)
            throw GeminiError.apiError(statusCode: http.statusCode, message: errMsg)
        }

        guard let json = try JSONSerialization.jsonObject(with: data) as? [String: Any],
              let candidates = json["candidates"] as? [[String: Any]],
              let first = candidates.first else {
            throw GeminiError.invalidResponse(detail: "No candidates returned")
        }

        let finishReason = first["finishReason"] as? String ?? "unknown"
        guard let content = first["content"] as? [String: Any],
              let respParts = content["parts"] as? [[String: Any]] else {
            throw GeminiError.invalidResponse(detail: "Empty content (finishReason: \(finishReason))")
        }

        // Skip internal thought parts (`"thought": true`) so only the actual spoken answer is extracted.
        let answerTexts = respParts.compactMap { part -> String? in
            if (part["thought"] as? Bool) == true { return nil }
            return part["text"] as? String
        }
        let combined = answerTexts.joined(separator: " ").trimmingCharacters(in: .whitespacesAndNewlines)
        guard !combined.isEmpty else {
            throw GeminiError.invalidResponse(detail: "Empty text (finishReason: \(finishReason))")
        }
        return combined
    }

    private func discoverAvailableFlashModel(apiKey: String) async throws -> String? {
        guard let url = URL(string: "https://generativelanguage.googleapis.com/v1beta/models?key=\(apiKey)") else {
            return nil
        }
        let (data, response) = try await session.data(from: url)
        guard let http = response as? HTTPURLResponse, (200 ..< 300).contains(http.statusCode),
              let json = try JSONSerialization.jsonObject(with: data) as? [String: Any],
              let models = json["models"] as? [[String: Any]] else {
            return nil
        }

        let validNames: [String] = models.compactMap { item in
            guard let name = item["name"] as? String,
                  let methods = item["supportedGenerationMethods"] as? [String],
                  methods.contains("generateContent") else { return nil }
            let short = name.hasPrefix("models/") ? String(name.dropFirst(7)) : name
            let lower = short.lowercased()
            guard lower.contains("gemini"), lower.contains("flash"),
                  !lower.contains("tts"), !lower.contains("audio"), !lower.contains("image"),
                  !lower.contains("omni"), !lower.contains("live"), !lower.contains("thinking") else {
                return nil
            }
            return short
        }

        return validNames.sorted().last
    }

    private func parseObjectJSON(_ raw: String) -> GeminiObjectResult? {
        let trimmed = raw
            .replacingOccurrences(of: "```json", with: "")
            .replacingOccurrences(of: "```", with: "")
            .trimmingCharacters(in: .whitespacesAndNewlines)

        guard let start = trimmed.firstIndex(of: "{"),
              let end = trimmed.lastIndex(of: "}"),
              let data = String(trimmed[start ... end]).data(using: .utf8),
              let dict = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
              let spoken = dict["spoken"] as? String,
              !spoken.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty else {
            return nil
        }

        let label = (dict["label"] as? String)?.trimmingCharacters(in: .whitespacesAndNewlines)
        let hardnessStr = (dict["hardness"] as? String)?.lowercased().trimmingCharacters(in: .whitespacesAndNewlines)
        let hardness: SurfaceHardness?
        switch hardnessStr {
        case "hard": hardness = .hard
        case "soft": hardness = .soft
        case "person": hardness = .person
        default: hardness = nil
        }

        return GeminiObjectResult(
            spokenDescription: spoken.trimmingCharacters(in: .whitespacesAndNewlines),
            shortLabel: (label?.isEmpty == false) ? label : nil,
            hardness: hardness
        )
    }

    private func extractErrorMessage(from data: Data) -> String? {
        guard let json = try? JSONSerialization.jsonObject(with: data) as? [String: Any],
              let err = json["error"] as? [String: Any],
              let msg = err["message"] as? String else {
            return nil
        }
        return msg
    }

    private func formatDist(_ meters: Float) -> String {
        meters >= 4.0 ? "clear (>4m)" : String(format: "%.1fm", meters)
    }

    private func stairsText(_ state: StairsState) -> String {
        switch state {
        case .none: return "none"
        case .stairsUpAhead: return "stairs going UP ahead"
        case .stairsDownAhead: return "stairs going DOWN ahead"
        }
    }
}
