# Aether C++ — 3D nebula reconstruction from 2D images

C++17 port of the Aether project. The MiDaS depth model runs through **ONNX Runtime**.

## Project layout

```
aether/
├── CMakeLists.txt
├── config/default.yaml
├── models/midas_v21_small_256.onnx     (downloaded, not versioned)
├── third_party/
│   ├── stb_image.h
│   ├── stb_image_write.h
│   └── onnxruntime-win-x64-1.32.0/     (downloaded, not versioned)
└── src/
    ├── main.cpp        CLI: visualize, generate-sample, export, download, selftest
    ├── types.h         vec3, image, point_cloud, mesh, volume
    ├── config.h        config structs, YAML reader, ONNX model lookup
    ├── pipeline.h      nebula_pipeline (process, render, export, cinematic)
    ├── io/
    │   ├── image.h     PNG load/save, resize, blur, star removal
    │   ├── dataset.h   synthetic nebula, URL/Kaggle download
    │   └── exporters.h PLY, VTK, VTI, depth map (.npy / PNG)
    ├── depth/
    │   └── depth.h     astronomical depth, MiDaS ONNX, hybrid (auto fallback)
    ├── geometry/
    │   └── geometry.h  point cloud, closed double-sided mesh, volume
    ├── spectral/
    │   └── spectral.h  OIII/Hα/SII decomposition, ionization, shells
    ├── morphology/
    │   └── morphology.h bipolar/toroidal/ellipsoidal models, deprojection, camera
    └── rendering/
        ├── rendering.h software renderer (points, triangles, volume, stars), GIF
        └── viewer.h    interactive Win32 window (rotate, zoom, reset)
```

## Dependencies

- Visual Studio (MSVC), CMake, Ninja
- `third_party/stb_image.h` and `third_party/stb_image_write.h`
- `third_party/onnxruntime-win-x64-1.32.0/` (ONNX Runtime 1.32.0)
- `models/midas_v21_small_256.onnx` (MiDaS v2.1 Small, ONNX)

### Download links

| File | Destination | URL |
|---|---|---|
| stb_image.h | `third_party/stb_image.h` | https://raw.githubusercontent.com/nothings/stb/master/stb_image.h |
| stb_image_write.h | `third_party/stb_image_write.h` | https://raw.githubusercontent.com/nothings/stb/master/stb_image_write.h |
| ONNX Runtime 1.32.0 (Windows x64) | unzip into `third_party/` | https://github.com/microsoft/onnxruntime/releases/download/v1.32.0/onnxruntime-win-x64-1.32.0.zip |
| MiDaS v2.1 Small ONNX | `models/midas_v21_small_256.onnx` | https://huggingface.co/julienkay/sentis-MiDaS/resolve/main/onnx/midas_v21_small_256.onnx |

Source pages: https://github.com/nothings/stb, https://github.com/microsoft/onnxruntime/releases, https://huggingface.co/julienkay/sentis-MiDaS

Download with `curl`:

```bat
curl -L -o third_party\stb_image.h https://raw.githubusercontent.com/nothings/stb/master/stb_image.h
curl -L -o third_party\stb_image_write.h https://raw.githubusercontent.com/nothings/stb/master/stb_image_write.h
curl -L -o third_party\ort.zip https://github.com/microsoft/onnxruntime/releases/download/v1.32.0/onnxruntime-win-x64-1.32.0.zip
tar -xf third_party\ort.zip -C third_party
del third_party\ort.zip
curl -L -o models\midas_v21_small_256.onnx https://huggingface.co/julienkay/sentis-MiDaS/resolve/main/onnx/midas_v21_small_256.onnx
```

### Sample images (public, Wikimedia Commons)

Downloaded into `data/samples/` with `Special:FilePath/<file>?width=900`:

| Local file | Wikimedia Commons file |
|---|---|
| `nebuleuse_orion.jpg` | https://commons.wikimedia.org/wiki/File:Orion_Nebula_-_Hubble_2006_mosaic_18000.jpg |
| `crabe.jpg` | https://commons.wikimedia.org/wiki/File:Crab_Nebula.jpg |
| `anneau.jpg` | https://commons.wikimedia.org/wiki/File:Hubble_reveals_the_Ring_Nebula%E2%80%99s_true_shape.jpg |
| `helix.jpg` | https://commons.wikimedia.org/wiki/File:Comets_Kick_up_Dust_in_Helix_Nebula_(PIA09178).jpg |
| `tarantule.jpg` | https://commons.wikimedia.org/wiki/File:A_New_View_of_the_Tarantula_Nebula.jpg |
| `carene.jpg` | https://commons.wikimedia.org/wiki/File:Eta_Carinae_Nebula_1.jpg |
| `papillon.jpg` | https://commons.wikimedia.org/wiki/File:NGC_6302_Hubble_2009.full.jpg |
| `tete_de_cheval.jpg` | https://commons.wikimedia.org/wiki/File:Hubble_Sees_a_Horsehead_of_a_Different_Color.jpg |
| `pacman.jpg` | https://commons.wikimedia.org/wiki/File:PacMan_Nebula,_NGC_281.jpg |

Model I/O: input `input_image [1,3,256,256]` RGB 0–1 (ImageNet normalization is inside the graph), output `output_depth`.
Path lookup: `AETHER_MIDAS_ONNX`, then `models/midas_v21_small_256.onnx`. If missing, hybrid mode uses astronomical depth only.

## Build (manual)

```bat
call "C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat"
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

Output: `build/aether.exe` (with `onnxruntime.dll` copied next to it).

## Usage

```bat
:: built-in tests
build\aether.exe selftest

:: synthetic image
build\aether.exe generate-sample --output data\samples\sample_nebula.png --width 512 --height 512 --seed 42

:: interactive 3D window (drag = rotate, wheel = zoom, R = reset, Esc/Q = quit)
build\aether.exe visualize --sample
build\aether.exe visualize --image data\samples\crabe.jpg --rep mesh
build\aether.exe visualize --image data\samples\crabe.jpg --rep mesh --threshold 0.06

:: PNG screenshot (no window)
build\aether.exe visualize --sample --rep mesh --screenshot data\outputs\mesh.png
build\aether.exe visualize --sample --rep volume --headless

:: spectral + shells
build\aether.exe visualize --sample --rep mesh --spectral --spectral-mode hubble_sho

:: morphological deprojection
build\aether.exe visualize --sample --deproject --morphology bipolar --inclination 45 --pa 15 --rep point_cloud

:: GIF animation
build\aether.exe visualize --sample --rep point_cloud --cinematic data\outputs\orbit.gif --cinematic-mode orbit

:: export
build\aether.exe export --image data\samples\sample_nebula.png --rep mesh --output data\outputs\nebula.ply

:: download
build\aether.exe download --url https://exemple/image.zip --dest data\dataset
```

Options: `--image`, `--sample`, `--rep {point_cloud,mesh,volume}`, `--model {hybrid,astronomical,midas_small,dpt_hybrid,dpt_large}`, `--device`, `--scale`, `--threshold`, `--config`, `--spectral`, `--spectral-mode`, `--deproject`, `--morphology`, `--inclination`, `--pa`, `--cinematic`, `--cinematic-mode`, `--export`, `--screenshot`, `--headless`.
`--device` is accepted but ONNX Runtime runs on CPU.
