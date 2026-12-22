// swift-tools-version: 5.9
import PackageDescription

let package = Package(
    name: "ClearPathCore",
    platforms: [
        .iOS(.v16),
        .macOS(.v13)
    ],
    products: [
        .library(name: "ClearPathCore", targets: ["ClearPathCore"])
    ],
    targets: [
        .target(
            name: "ClearPathCore",
            path: "Sources/ClearPathCore"
        ),
        .testTarget(
            name: "ClearPathCoreTests",
            dependencies: ["ClearPathCore"],
            path: "Tests/ClearPathCoreTests"
        )
    ]
)
