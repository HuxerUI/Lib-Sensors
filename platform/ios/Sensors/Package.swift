// swift-tools-version: 5.9

import PackageDescription

let package = Package(
    name: "Sensors",
    platforms: [
        .iOS(.v15),
    ],
    products: [
        .library(
            name: "Sensors",
            targets: ["Sensors"]
        ),
    ],
    targets: [
        .target(name: "Sensors"),
    ]
)
