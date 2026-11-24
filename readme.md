# Godot MMD

A Godot C# plugin (`MMDImport`) for importing MikuMikuDance **PMX** models (`.pmx`) and **VMD** motions (`.vmd`).

Models and animations are evaluated at runtime rather than converted into standard Godot animation/physics nodes, with rigid body physics powered by [BulletSharp.PureCSharp](https://www.nuget.org/packages/BulletSharp.PureCSharp). This project is designed primarily for rendering and recording videos, so it may not be suitable for real-time gameplay.

## Features

- **PMX Importer (`.pmx`)**: Imports meshes, materials, skeletons, morphs, IK, append bones, and Bullet physics rigid bodies/joints (default scale `0.1`), with automatic dynamic/static GI mode detection for characters vs. stages.
- **VMD Importer (`.vmd`)**: Imports model bone/morph animations as `VMDResource` and camera animations as `VMDCameraResource`.
- **Pure C# Physics**: Uses `BulletSharp.PureCSharp` via NuGet—no native `libbulletc.dll` required.
- **Video Recording & Camera Scripts (`Scripts/`)**:
  - `MMDCamera`: `Camera3D` controller for playing `VMDCameraResource` camera motions.
  - `Mp4Movie`: Pipes frames from Godot's **Movie Maker** mode directly to `ffmpeg` for MP4 encoding (`X264`, `H264_NVEnc`, `HEVC_NVEnc`, `QSV`, `AV1_NVEnc`).
  - `FreeLookCamera` / `ShowFPS`: Helper scripts for scene previewing.

## Requirements

- **Godot Engine 4.4+** (.NET edition)
- **.NET SDK 8.0** or later
- **FFmpeg** in system `PATH` *(optional, required only for `Mp4Movie` MP4 video recording)*

## How to Use

### 1. Setup

1. Open this project in Godot (.NET), or copy `addons/MMDImport` (and optionally `Scripts/`) into your own Godot C# project and add the `BulletSharp.PureCSharp` (`0.1.0`) NuGet package to your `.csproj`:
   ```xml
   <PackageReference Include="BulletSharp.PureCSharp" Version="0.1.0" />
   ```
2. Build the C# solution in Godot (**Build** button in the top-right corner or `dotnet build`).
3. Enable **MMDImport** in **Project -> Project Settings -> Plugins**.

### 2. Models & Motions

1. Place `.pmx` models (with their texture files) and `.vmd` motion files anywhere in the project folder to import them automatically.
2. Instantiate the imported `.pmx` scene into your 3D scene and assign imported `.vmd` (`VMDResource`) motions on the model node in the Inspector.

### 3. Camera Motion

1. Add a `Camera3D` node and attach `Scripts/MMDCamera.cs`.
2. Assign an imported camera `.vmd` (`VMDCameraResource`) to `Vmd Resource` in the Inspector.

### 4. Recording MP4 Video (Optional)

1. Make sure `ffmpeg` is installed and available in your system `PATH`.
2. Add a `Node` to your scene and attach `Scripts/Mp4Movie.cs`.
3. Configure `Movie` (output `.mp4` path), `Encoder`, `Start Time`, and `End Time` (and optionally `Remove On Record` / `Remove On Play` nodes).
4. Set the desired recording frame rate in **Project Settings -> Editor -> Movie Writer -> FPS**, enable Godot's **Movie Maker** mode, and run the scene.
