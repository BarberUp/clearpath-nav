# ClearPath — iPhone LiDAR Indoor Navigator (Micro-Navigation v1)

ClearPath turns an **iPhone 13 Pro** (or any LiDAR-equipped iPhone Pro) into a real-time indoor obstacle, doorway, and drop-off assistant using **3D spatial audio sonar**, **Core Haptics**, and **VoiceOver-friendly speech**.

---

## Features in v1 (Indoor Micro-Navigation)

* **Gravity-Aligned 3D LiDAR Corridor Scanning:** Unprojects ARKit `smoothedSceneDepth` into 3D world space aligned with gravity so tilting your phone down never falsely flags the floor as a wall.
* **5-Sector Proximity & Open-Path Finder:** Monitors Far-Left, Left, Center, Right, and Far-Right zones up to 4.5m and computes the widest clear walking heading when blocked.
* **Drop-Off & Low Step Detection:** Tracks the floor plane and fires an urgent descending audio + triple-pulse haptic warning if the floor drops away ahead (descending stairs, ledges).
* **ARKit Surface Labeling:** Uses the 13 Pro's LiDAR mesh classification to identify obstacles (`wall`, `door`, `table`, `chair`, `window`).
* **3D Spatial Audio Sonar (`AVAudioEnvironmentNode`):** Distance-paced marimba sonar pings positioned in 3D space (HRTF with AirPods/headphones; stereo panning on iPhone speaker). Silent when clear (> 2.3m).
* **Eyes-Closed Gesture Pad:**
  * **Single Tap anywhere:** Speaks a concise summary of what is ahead + plays a spatial open-path beacon toward the clearest gap.
  * **Double Tap anywhere:** Pause / Resume scanning.
  * **Swipe Left / Right:** Cycle modes (*Sonar + Haptics + Voice* → *Haptics + Voice* → *Voice Assistant* → *Haptics Only*).
  * **Long Press:** Recalibrate floor height.

---

## How to Build & Install onto Your iPhone 13 Pro from Windows

Because iOS apps require macOS/Xcode to compile, this project includes a ready-to-run **GitHub Actions workflow** (`.github/workflows/build-ipa.yml`) that runs the unit tests and compiles an unsigned `ClearPath-unsigned.ipa` in the cloud for free.

### Step 1: Push this folder to GitHub
1. Create a new repository on [GitHub](https://github.com/new) (public or private—free accounts include macOS Actions minutes).
2. In PowerShell inside this folder:
   ```powershell
   git init
   git add .
   git commit -m "Initial ClearPath LiDAR navigator"
   git branch -M main
   git remote add origin https://github.com/<your-username>/<your-repo>.git
   git push -u origin main
   ```

### Step 2: Download `ClearPath-unsigned.ipa`
1. Open your repository on GitHub and click the **Actions** tab.
2. Wait ~3–5 minutes for **Build ClearPath Unsigned IPA** to finish (green checkmark).
3. Scroll down to **Artifacts** and download **`ClearPath-unsigned-ipa`**, then unzip it to get `ClearPath-unsigned.ipa`.

### Step 3: Sideload onto your iPhone 13 Pro from Windows
The easiest tool on Windows is **Sideloadly** (or **AltStore**):
1. Install **iTunes** (non-Microsoft Store version) and **Sideloadly** on Windows.
2. Connect your iPhone 13 Pro via USB and tap **Trust** on the iPhone.
3. Open Sideloadly, drag **`ClearPath-unsigned.ipa`** into it, enter your Apple ID, and click **Start**.
4. On your iPhone:
   * Go to **Settings → Privacy & Security → Developer Mode** and turn it ON (if not already enabled; requires a quick reboot).
   * Go to **Settings → General → VPN & Device Management**, tap your Apple ID profile, and tap **Trust**.
5. Launch **ClearPath** and grant Camera access!

*(Note: Free Apple ID sideloaded apps expire after 7 days; Sideloadly can auto-refresh over Wi-Fi.)*

---

## Tips for Testing Eyes-Closed at Home

1. **Start with eyes open first** for 30 seconds to watch the live top-down LiDAR radar and hear how the sonar tempo and haptics respond as you walk up to a wall, chair, and doorway.
2. **Wear headphones or AirPods** for the best 3D left/right spatial audio separation.
3. **Hold the iPhone upright (portrait)** around chest or waist height, tilted roughly **15° downward** so LiDAR sees both furniture/walls ahead and the floor/stairs in front of your feet.
4. **Known LiDAR limitations:** Clear glass doors, mirrors, very thin chair/table legs, matte-black surfaces, and overhead objects outside the camera's view may not reflect LiDAR reliably. Walk slowly and always prioritize safety.

---

## Next Planned Milestone (Phase 2: Berkeley & Anywhere Outdoor Navigation)
* Offline **Region Pack** builder (OpenStreetMap pedestrian graphs + USGS 1m LiDAR elevation/slope grades for UC Berkeley and downloadable packs for any city/campus).
* Macro turn-by-turn spatial audio beacons layered seamlessly on top of this real-time LiDAR obstacle engine.
