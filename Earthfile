VERSION 0.8

# Target base con toolchain y dependencias

base-system:
    FROM ubuntu:22.04

    RUN rm -f /etc/apt/apt.conf.d/docker-clean && \
        echo 'Binary::apt::APT::Keep-Downloaded-Packages "true";' > /etc/apt/apt.conf.d/keep-cache

    ENV DEBIAN_FRONTEND=noninteractive

    RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
        --mount=type=cache,target=/var/lib/apt,sharing=locked \
        apt-get update

the-base:
    FROM +base-system

    RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
        --mount=type=cache,target=/var/lib/apt,sharing=locked \
        apt-get update && \
        apt-get install -y --no-install-recommends \
            build-essential \
            cmake \
            ninja-build \
            ccache \
            git \
            libzip-dev \
            pkg-config \
            libasound2-dev \
            libjack-jackd2-dev \
            libx11-dev \
            libxcomposite-dev \
            libxcursor-dev \
            libxext-dev \
            libxinerama-dev \
            libxrandr-dev \
            libxrender-dev \
            libfontconfig1-dev \
            libfreetype6-dev \
            libglu1-mesa-dev \
            mesa-common-dev \
            libgl1-mesa-dev \
            libssl-dev \
            libcurl4-openssl-dev \
            libfluidsynth-dev \
            libopencv-dev

    # El límite por defecto de ccache (5G) queda justo para JUCE + app + tests
    # en dos configuraciones (Release y Debug); da margen para que las entradas
    # no se evicten entre builds.
    ENV CCACHE_MAXSIZE=10G

    WORKDIR /opt/soundtable

    COPY reacTIVision ./reacTIVision
    COPY JUCE ./JUCE
    COPY external ./external

    COPY CMakeLists.txt ./
    COPY resources ./resources
    COPY core ./core
    COPY tracker ./tracker

# Stage auxiliar: refresca los mtimes de las fuentes según su hash de
# contenido. Earthly asigna un mtime congelado (~2020) a todo lo que copia,
# así que ninja nunca detectaría cambios de contenido contra un build dir
# persistente. Aquí comparamos cada archivo contra el hash guardado en un
# cache mount y hacemos touch solo de los que cambiaron: ninja recompila
# únicamente lo modificado.
#
# Código propio: hash por archivo. Terceros (JUCE/reacTIVision/external):
# hash de todo el árbol; si cambian (p.ej. bump de submodule) se toca el
# árbol completo y ccache se encarga de que lo no modificado sea barato.
sync-mtimes:
    FROM +the-base

    RUN --mount=type=cache,target=/opt/soundtable/.srcstate,sharing=locked \
        find core tracker resources CMakeLists.txt -type f \
            -exec sh -c '\
                for f do \
                    h="$(sha1sum "$f")"; h="${h%% *}"; \
                    pf=".srcstate/$f"; \
                    if [ ! -f "$pf" ] || [ "$(cat "$pf")" != "$h" ]; then \
                        touch "$f"; \
                        mkdir -p "$(dirname "$pf")"; \
                        printf "%s" "$h" > "$pf"; \
                    fi; \
                done' sh {} + && \
        for d in JUCE reacTIVision external; do \
            h="$(find "$d" -type f -print0 | sort -z | xargs -0 sha1sum | sha1sum)"; h="${h%% *}"; \
            if [ ! -f ".srcstate/$d.sum" ] || [ "$(cat ".srcstate/$d.sum")" != "$h" ]; then \
                find "$d" -type f -exec touch {} +; \
                printf "%s" "$h" > ".srcstate/$d.sum"; \
            fi; \
        done

# Stage auxiliar: calcula la versión por defecto a partir de git.
# Solo necesita .git, no el toolchain ni las fuentes: así hereda de
# +base-system y sigue en cache aunque cambie el código.
version-info:
    FROM +base-system

    RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
        --mount=type=cache,target=/var/lib/apt,sharing=locked \
        apt-get update && apt-get install -y --no-install-recommends git

    WORKDIR /opt/soundtable

    # Copiamos metadatos de git para poder obtener la versión del repositorio
    COPY .git ./.git

    RUN set -eux; \
        VERSION="$(git describe --tags --always || echo dev)"; \
        VERSION="${VERSION#v}"; \
        printf '%s\n' "${VERSION}" > version.txt

    SAVE ARTIFACT version.txt

# Target principal: compila soundtable-core (JUCE) y soundtable-tracker (OpenCV)
#
# Estrategia de cacheo:
#  - ccache montado como cache mount (compartido con +test): los objetos de
#    JUCE/terceros que no cambian se recuperan sin recompilar.
#  - Directorio de build persistente POR CONFIGURACIÓN (build-release aquí,
#    build-tests en +test): cmake/ninja hacen builds incrementales de verdad y
#    alternar +build y +test ya no pisa el CMakeCache del otro, que forzaba un
#    rebuild completo. +sync-mtimes garantiza que los mtimes reflejen cambios
#    de contenido.
#  - Los binarios se copian a dist/ (dentro de la imagen, fuera del mount)
#    porque SAVE ARTIFACT no ve el contenido de un cache mount.

build:
    FROM +sync-mtimes

    # Versión calculada desde los tags de git por el stage version-info:
    # fuente única de verdad compartida con los metadatos del AppImage.
    COPY +version-info/version.txt ./version.txt

    RUN --mount=type=cache,target=/root/.cache/ccache,sharing=locked \
        --mount=type=cache,target=/opt/soundtable/build-release,sharing=locked \
        mkdir -p build-release dist && \
        cd build-release && \
        cmake -G Ninja \
            -DCMAKE_BUILD_TYPE=Release \
            -DSOUNDTABLE_BUILD_TESTS=OFF \
            -DSOUNDTABLE_VERSION_STRING="$(cat ../version.txt)" \
            -DCMAKE_C_COMPILER_LAUNCHER=ccache \
            -DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
            .. && \
        cmake --build . --config Release -- -j$(nproc) && \
        cp core/soundtable-core_artefacts/Release/Soundtable ../dist/Soundtable && \
        cp soundtable-tracker ../dist/soundtable-tracker && \
        { ccache -s 2>&1 | grep -iE "hit|miss|cachedir" || true; }

    # Exportamos los binarios al host como artefactos locales.
    SAVE ARTIFACT dist/Soundtable AS LOCAL build/Soundtable
    SAVE ARTIFACT dist/soundtable-tracker AS LOCAL build/soundtable-tracker

windows-toolchain:
    FROM --platform=linux/amd64 ubuntu:24.04

    ENV DEBIAN_FRONTEND=noninteractive
    RUN apt-get update -qq && \
        apt-get install -y -qq --no-install-recommends \
            build-essential ca-certificates clang-18 cmake curl git \
            libfreetype6-dev libfontconfig1-dev libgl1-mesa-dev \
            libx11-dev libxcomposite-dev libxcursor-dev libxext-dev \
            libxinerama-dev libxrandr-dev libxrender-dev \
            lld-18 llvm-18 ninja-build pkg-config python3 unzip && \
        rm -rf /var/lib/apt/lists/*

    # xwin obtains the SDK and compiler runtime from Microsoft's distribution.
    # The SDK is used only to build; do not export the SDK or its import libraries.
    ARG XWIN_VERSION=0.10.0
    ARG XWIN_SHA256=d870eb4b2f390878af6da1ccd3cf321d22fcb72720984853b4be732ae597fc88
    ARG MSVC_MANIFEST_VERSION=17
    ARG WINDOWS_SDK_VERSION=10.0.26100
    ARG MSVC_CRT_VERSION=14.41.17.11
    RUN curl -fsSL --retry 3 \
            "https://github.com/Jake-Shadle/xwin/releases/download/${XWIN_VERSION}/xwin-${XWIN_VERSION}-x86_64-unknown-linux-musl.tar.gz" \
            -o /tmp/xwin.tar.gz && \
        printf '%s  %s\n' "$XWIN_SHA256" /tmp/xwin.tar.gz | sha256sum -c - && \
        mkdir /tmp/xwin && tar -xzf /tmp/xwin.tar.gz -C /tmp/xwin --strip-components=1 && \
        /tmp/xwin/xwin --accept-license --manifest-version "$MSVC_MANIFEST_VERSION" --arch x86_64 \
            --sdk-version "$WINDOWS_SDK_VERSION" --crt-version "$MSVC_CRT_VERSION" \
            --cache-dir /tmp/xwin-cache splat --output /opt/windows-sdk && \
        rm -rf /tmp/xwin /tmp/xwin.tar.gz /tmp/xwin-cache

    # Ubuntu lacks the clang-cl alias. JUCE spells this SDK include with a
    # capital D, which the SDK's case-insensitive Windows host normally accepts.
    RUN ln -sfn clang /usr/lib/llvm-18/bin/clang-cl && \
        test -f /opt/windows-sdk/sdk/include/um/dbghelp.h && \
        ln -sfn dbghelp.h /opt/windows-sdk/sdk/include/um/Dbghelp.h
    COPY CMakeLists.txt /opt/windows-toolchain/CMakeLists.txt

windows-toolchain-check:
    FROM +windows-toolchain
    WORKDIR /opt/windows-toolchain-check
    RUN printf '%s\n' 'cmake_minimum_required(VERSION 3.22)' \
            'project(WindowsToolchainCheck LANGUAGES CXX RC)' \
            'add_executable(probe probe.cpp probe.rc)' > CMakeLists.txt && \
        printf '%s\n' '#include <windows.h>' '#include <string>' \
            'int main() { return std::wstring(L"probe").size() == 5 && GetCurrentProcessId() ? 0 : 1; }' > probe.cpp && \
        printf '%s\n' '#include <windows.h>' '1 RCDATA { 1 }' > probe.rc && \
        cmake -G Ninja -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=/opt/windows-toolchain/CMakeLists.txt && \
        cmake --build build && \
        /usr/lib/llvm-18/bin/llvm-readobj --file-headers build/probe.exe | grep 'IMAGE_FILE_MACHINE_AMD64'

windows-downloads:
    FROM --platform=linux/amd64 ubuntu:24.04
    WORKDIR /opt/windows-inputs

    # Keep downloads independent of the app sources and cross-toolchain.
    RUN apt-get update -qq && \
        apt-get install -y -qq --no-install-recommends binutils ca-certificates curl unzip && \
        rm -rf /var/lib/apt/lists/*

    ARG ZLIB_VERSION=1.3.2
    ARG ZLIB_SHA256=bb329a0a2cd0274d05519d61c667c062e06990d72e125ee2dfa8de64f0119d16
    ARG LIBZIP_VERSION=1.11.4
    ARG LIBZIP_SHA256=8a247f57d1e3e6f6d11413b12a6f28a9d388de110adc0ec608d893180ed7097b
    ARG FLUIDSYNTH_VERSION=2.6.1
    ARG FLUIDSYNTH_SHA256=fab7a2e4b85675b66970f97a39bbc239729c5e0f237198b5922a6a73cbc8677c
    RUN set -eu; \
        fluidsynth_archive="fluidsynth-v${FLUIDSYNTH_VERSION}-win10-x64-cpp11"; \
        curl -fsSL --retry 3 "https://github.com/madler/zlib/releases/download/v${ZLIB_VERSION}/zlib-${ZLIB_VERSION}.tar.gz" -o zlib.tar.gz; \
        curl -fsSL --retry 3 "https://libzip.org/download/libzip-${LIBZIP_VERSION}.tar.xz" -o libzip.tar.xz; \
        curl -fsSL --retry 3 \
            "https://github.com/FluidSynth/fluidsynth/releases/download/v${FLUIDSYNTH_VERSION}/${fluidsynth_archive}.zip" \
            -o /tmp/fluidsynth.zip; \
        printf '%s  %s\n' \
            "$ZLIB_SHA256" zlib.tar.gz \
            "$LIBZIP_SHA256" libzip.tar.xz \
            "$FLUIDSYNTH_SHA256" /tmp/fluidsynth.zip \
            | sha256sum --strict -c -; \
        unzip -q /tmp/fluidsynth.zip; \
        mv "$fluidsynth_archive" fluidsynth; \
        rm /tmp/fluidsynth.zip

    # Versions of the DLLs shipped in the selected FluidSynth SDK.
    ARG SNDFILE_VERSION=1.2.2
    ARG SDL_VERSION=3.2.10
    RUN set -eu; \
        check_dll_version() { \
            actual="$(strings -el "fluidsynth/bin/$1" | \
                awk '/^FileVersion$/ && getline {gsub(/,[[:space:]]*/, "."); sub(/[.]0$/, ""); print; exit}')"; \
            if [ "$actual" != "$2" ]; then \
                printf '%s: expected version %s, found %s\n' "$1" "$2" "${actual:-unknown}" >&2; \
                return 1; \
            fi; \
        }; \
        check_dll_version sndfile.dll "$SNDFILE_VERSION"; \
        check_dll_version SDL3.dll "$SDL_VERSION"; \
        mkdir licenses; \
        curl -fsSL --retry 3 "https://raw.githubusercontent.com/FluidSynth/fluidsynth/v${FLUIDSYNTH_VERSION}/LICENSE" -o licenses/fluidsynth.txt; \
        curl -fsSL --retry 3 "https://raw.githubusercontent.com/libsndfile/libsndfile/${SNDFILE_VERSION}/COPYING" -o licenses/libsndfile.txt; \
        curl -fsSL --retry 3 "https://raw.githubusercontent.com/libsdl-org/SDL/release-${SDL_VERSION}/LICENSE.txt" -o licenses/SDL.txt

    SAVE ARTIFACT /opt/windows-inputs

windows-deps:
    FROM +windows-toolchain
    WORKDIR /opt/windows-deps
    COPY +windows-downloads/windows-inputs ./inputs

    # Keep libzip and zlib static; use the validated upstream FluidSynth SDK.
    RUN set -eu; \
        mv inputs/fluidsynth inputs/licenses .; \
        mkdir /tmp/zlib-src /tmp/libzip-src; \
        tar -xf inputs/zlib.tar.gz -C /tmp/zlib-src --strip-components=1; \
        tar -xf inputs/libzip.tar.xz -C /tmp/libzip-src --strip-components=1; \
        cmake -S /tmp/zlib-src -B /tmp/zlib-build -G Ninja \
            -DCMAKE_TOOLCHAIN_FILE=/opt/windows-toolchain/CMakeLists.txt \
            -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/windows-deps \
            -DZLIB_BUILD_SHARED=OFF -DZLIB_BUILD_TESTING=OFF; \
        cmake --build /tmp/zlib-build --parallel 4; \
        cmake --install /tmp/zlib-build; \
        cmake -S /tmp/libzip-src -B /tmp/libzip-build -G Ninja \
            -DCMAKE_TOOLCHAIN_FILE=/opt/windows-toolchain/CMakeLists.txt \
            -DCMAKE_POLICY_DEFAULT_CMP0091=NEW \
            -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/windows-deps \
            -DCMAKE_PREFIX_PATH=/opt/windows-deps \
            -DZLIB_LIBRARY_RELEASE=/opt/windows-deps/lib/zs.lib \
            -DBUILD_SHARED_LIBS=OFF -DBUILD_TOOLS=OFF -DBUILD_REGRESS=OFF \
            -DBUILD_EXAMPLES=OFF -DBUILD_DOC=OFF -DBUILD_OSSFUZZ=OFF; \
        cmake --build /tmp/libzip-build --parallel 4; \
        cmake --install /tmp/libzip-build; \
        cp /tmp/zlib-src/LICENSE licenses/zlib.txt; \
        cp /tmp/libzip-src/LICENSE licenses/libzip.txt; \
        rm -rf inputs /tmp/zlib-src /tmp/zlib-build /tmp/libzip-src /tmp/libzip-build

windows:
    FROM +windows-deps
    WORKDIR /opt/soundtable

    # JUCE's Windows object files request mixed-case SDK libraries by name.
    RUN set -eu; cd /opt/windows-sdk/sdk/lib/um/x86_64; \
        for name in Dwrite D2d1 DComp DbgHelp; do \
            lowercase="$(printf '%s' "$name" | tr '[:upper:]' '[:lower:]')"; \
            test -f "$lowercase.lib"; \
            ln -sfn "$lowercase.lib" "$name.lib"; \
        done

    COPY +version-info/version.txt ./version.txt
    COPY JUCE ./JUCE
    COPY CMakeLists.txt ./
    COPY resources ./resources
    COPY core ./core

    # Also limit the native juceaide build, which runs during configuration.
    ARG BUILD_JOBS=4
    ENV CMAKE_BUILD_PARALLEL_LEVEL=$BUILD_JOBS
    RUN cmake -S . -B build-windows -G Ninja \
            -DCMAKE_TOOLCHAIN_FILE=/opt/windows-toolchain/CMakeLists.txt \
            -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=/opt/windows-deps \
            -DZLIB_LIBRARY_RELEASE=/opt/windows-deps/lib/zs.lib \
            -DSOUNDTABLE_FLUIDSYNTH_SDK=/opt/windows-deps/fluidsynth \
            -DSOUNDTABLE_ENABLE_TRACKER=OFF -DSOUNDTABLE_BUILD_TESTS=OFF \
            -DSOUNDTABLE_VERSION_STRING="$(cat version.txt)" && \
        cmake --build build-windows --target soundtable-core && \
        mkdir windows-x64 && \
        cp build-windows/core/soundtable-core_artefacts/Release/Soundtable.exe windows-x64/ && \
        cp /opt/windows-deps/fluidsynth/bin/*.dll windows-x64/ && \
        cp -r /opt/windows-deps/licenses windows-x64/

    # Check the shipped PE files and their import closure before exporting.
    RUN set -eu; cd windows-x64; \
        for dll in libfluidsynth-3.dll sndfile.dll SDL3.dll; do test -s "$dll"; done; \
        sdk_lib=/opt/windows-sdk/sdk/lib; \
        available="$(find . -maxdepth 1 -iname '*.dll' -printf '%f\n'; \
            find "$sdk_lib/um/x86_64" "$sdk_lib/ucrt/x86_64" -maxdepth 1 -iname '*.lib' -printf '%f\n' \
                | sed 's/\.lib$/.dll/i'; \
            printf '%s\n' ucrtbase.dll msvcrt.dll)"; \
        for file in Soundtable.exe ./*.dll; do \
            pe="$(/usr/lib/llvm-18/bin/llvm-readobj --file-headers --coff-imports "$file")"; \
            printf '%s\n' "$pe" | grep -q 'Machine: IMAGE_FILE_MACHINE_AMD64'; \
            if [ "$file" = Soundtable.exe ]; then \
                printf '%s\n' "$pe" | grep -q 'Subsystem: IMAGE_SUBSYSTEM_WINDOWS_GUI'; \
            fi; \
            imports="$(printf '%s\n' "$pe" | awk 'tolower($1) == "name:" && tolower($2) ~ /[.]dll$/ {print $2}')"; \
            test -n "$imports"; \
            for dll in $imports; do \
                printf '%s\n' "$available" | grep -Fxiq -- "$dll" || \
                    { printf '%s has unresolved import: %s\n' "$file" "$dll" >&2; exit 1; }; \
            done; \
            printf 'Verified x64 and DLL imports: %s\n' "$file"; \
        done

    SAVE ARTIFACT windows-x64 AS LOCAL build/windows-x64


# Target AppDir: ensambla el árbol AppDir completo — binarios, clausura de
# dependencias vía linuxdeploy, poda de librerías, cirugía de binding lazy y
# smoke test — y lo exporta como directorio local en build/AppDir.
#
# El bucle de iteración no pasa por aquí: tools/refresh-appdir.sh copia los
# binarios de +build dentro de build/AppDir ya ensamblado (AppRun exporta
# LD_LIBRARY_PATH, así cualquier binario resuelve sus librerías en el host).
# +appdir vuelve a ejecutarse solo cuando cambia el conjunto de dependencias
# de los binarios (p. ej. al enlazar una librería nueva).

appdir:
    FROM +base-system

    # Herramientas y librerías de runtime necesarias para ensamblar el AppDir:
    #  - linuxdeploy: curl, file, ca-certificates.
    #  - binutils/patchelf: podar dependencias DT_NEEDED y stripear binarios.
    #  - python3: surgery de DT_FLAGS (clear BIND_NOW) para el binding lazy.
    #  - xvfb: display virtual para el smoke test de Soundtable — la ruta
    #    GUI (carga de proyecto) solo se ejercita con X.
    #  - libopencv-*: runtime del tracker (core/imgproc/videoio/highgui).
    #    imgcodecs llega transitivamente vía videoio/highgui.
    #  - libzip4/libfluidsynth3: runtime de Soundtable (RTZ/FluidSynth).
    RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
        --mount=type=cache,target=/var/lib/apt,sharing=locked \
        apt-get update && \
        apt-get install -y --no-install-recommends \
            curl \
            file \
            ca-certificates \
            binutils \
            patchelf \
            python3 \
            xvfb \
            libzip4 \
            libfluidsynth3 \
            libopencv-core4.5d \
            libopencv-imgproc4.5d \
            libopencv-highgui4.5d \
            libopencv-videoio4.5d

    # Descargamos linuxdeploy como AppImage (appimagetool vive en +appimage).
    RUN curl -L https://github.com/linuxdeploy/linuxdeploy/releases/download/continuous/linuxdeploy-x86_64.AppImage -o /usr/local/bin/linuxdeploy && \
        chmod +x /usr/local/bin/linuxdeploy

    RUN mkdir -p \
        /AppDir/resources \
        /AppDir/usr/bin \
        /AppDir/usr/share/applications \
        /AppDir/usr/share/icons/hicolor/256x256/apps \
        /AppDir/usr/share/metainfo \
        /AppDir/usr/share/mime/packages

    COPY --if-exists resources/reactableresources.zip /AppDir/resources/

    COPY resources/reactable-logo.png /AppDir/usr/share/icons/hicolor/256x256/apps/Soundtable.png

    # Copia/symlink en la raíz del AppDir para que appimagetool/linuxdeploy lo detecten como icono de AppImage
    RUN ln -sf usr/share/icons/hicolor/256x256/apps/Soundtable.png /AppDir/Soundtable.png && \
        ln -sf Soundtable.png /AppDir/.DirIcon

    COPY resources/app.desktop /AppDir/usr/share/applications/Soundtable.desktop
    #COPY resources/appstream.xml /AppDir/usr/share/metainfo/Soundtable.appdata.xml
    COPY resources/soundtable-rtz.xml /AppDir/usr/share/mime/packages/soundtable-rtz.xml

    ENV APPIMAGE_EXTRACT_AND_RUN=1
    ENV ARCH=x86_64

    COPY +build/Soundtable /AppDir/usr/bin/Soundtable
    COPY +build/soundtable-tracker /AppDir/usr/bin/soundtable-tracker
    COPY +version-info/version.txt /tmp/version.txt

    # linuxdeploy analiza los binarios, registra el .desktop y el icono, y copia dependencias compartidas
    RUN /usr/local/bin/linuxdeploy \
        --appdir /AppDir \
        --executable /AppDir/usr/bin/Soundtable \
        --executable /AppDir/usr/bin/soundtable-tracker \
        --desktop-file /AppDir/usr/share/applications/Soundtable.desktop \
        --icon-file /AppDir/usr/share/icons/hicolor/256x256/apps/Soundtable.png

    COPY resources/AppRun /tmp/soundtable-AppRun
    RUN rm -f /AppDir/AppRun && install -m 755 /tmp/soundtable-AppRun /AppDir/AppRun

    # Poda de librerías: linuxdeploy copia la clausura ldd completa de ambos
    # binarios y el empaquetado de Ubuntu arrastra mucho de lo que ninguna app
    # usa de verdad:
    #  - libopencv-imgcodecs linkea GDAL (GeoTIFF), GDCM (DICOM) y OpenEXR
    #    => mysqlclient, spatialite, geos, proj, hdf5, netcdf, cfitsio,
    #    xerces, poppler, lapack, json-c, charls, Half/Iex/IlmThread/Imath...
    #  - ffmpeg arrastra codecs que nunca decodificamos (x265, dav1d,
    #    de265, heif, codec2, shine, openmpt, gme, bluray, rsvg,
    #    chromaprint, srt/zmq...).
    #  - Backends de cámara (gphoto2/dc1394).
    # SDL2 se conserva: el driver SDL2 de FluidSynth enumera dispositivos en
    # new_fluid_settings() (SDL_WasInit/SDL_GetNumAudioDevices dentro de
    # fluid_sdl2_audio_driver_settings), antes de que audio.driver="null"
    # pueda evitarlo — es una ruta viva al cargar un proyecto, no está gated
    # por el setting, así que la ref lazy colgante revienta en runtime.
    # Se quita cada DT_NEEDED con patchelf y después se cascan las librerías
    # huérfanas que ningún archivo restante referencia. Se conservan la
    # pila OpenCV+gtk (video/imshow de soundtable-tracker) y ffmpeg.
    #
    # Regla del seed: una librería solo se poda si los referenciantes vivos
    # la usan exclusivamente con símbolos lazy (JUMP_SLOT: llamadas que se
    # resuelven al invocar la ruta de código — lazy garantizado por la
    # surgery BIND_NOW del paso siguiente). Si algún referente la usa con
    # reloc eager (GLOB_DAT: punteros a datos) o con símbolos versionados
    # (DT_VERNEED), patchelf --remove-needed deja la referencia colgando y
    # ld.so aborta al cargar ("symbol lookup error" o la aserción
    # "_dl_check_map_versions: needed != NULL"). Por eso se quedan:
    #  - libaom: GLOB_DAT de avcodec (aom_codec_av1_dx_algo, un dato).
    #  - librabbitmq/libzvbi: GLOB_DAT de avformat/avcodec (datos).
    #  - libmfx/libOpenCL/libva*/libvdpau: DT_VERNEED de avcodec/avutil.
    #  - libgphoto2_port: DT_VERNEED de videoio; pila pulse: verneed
    #    PULSE_0 de fluidsynth.
    # Las rutas vivas (cámara mjpeg/yuyv, imshow, FluidSynth con
    # audio.driver=null, zip/curl/fontconfig) nunca invocan los codecs
    # podados, así que sus refs lazy colgantes son inofensivas.
    # MJPEG decoding initializes OpenCV's imgcodecs registry, including
    # decoders for other formats. Keep its OpenEXR, GDAL, and GDCM libraries.
    RUN set -eux; \
        LIBDIR=/AppDir/usr/lib; \
        BINDIR=/AppDir/usr/bin; \
        du -sh /AppDir; \
        SEEDS="libx265.so.199 libdav1d.so.5 libde265.so.0 libheif.so.1 libcodec2.so.1.0 libshine.so.3 libopenmpt.so.0 libgme.so.0 libbluray.so.2 libudfread.so.0 librsvg-2.so.2 libchromaprint.so.1 libsrt-gnutls.so.1.4 libzmq.so.5 libnorm.so.1 libpgm-5.3.so.0 libgphoto2.so.6 libdc1394.so.25 libraw1394.so.11"; \
        for soname in $SEEDS; do \
            [ -e "$LIBDIR/$soname" ] || continue; \
            for f in "$LIBDIR"/*.so* "$BINDIR"/*; do \
                [ -f "$f" ] || continue; \
                if readelf -d "$f" 2>/dev/null | grep -qF "[$soname]"; then \
                    patchelf --remove-needed "$soname" "$f"; \
                fi; \
            done; \
            rm -f "$LIBDIR/$soname"; \
        done; \
        # Cascade: repetir hasta que ninguna librería quede sin referencias
        DUMP=/tmp/needed.tsv; \
        changed=1; \
        while [ "$changed" -eq 1 ]; do \
            changed=0; \
            : > "$DUMP"; \
            for f in "$LIBDIR"/*.so* "$BINDIR"/*; do \
                [ -f "$f" ] || continue; \
                readelf -d "$f" 2>/dev/null | awk -v n="$(basename "$f")" '/\(NEEDED\)/ { sub(/.*\[/, ""); sub(/\].*/, ""); print n "\t" $0 }' >> "$DUMP"; \
            done; \
            for lib in "$LIBDIR"/*.so*; do \
                [ -e "$lib" ] || continue; \
                base="$(basename "$lib")"; \
                refs="$(awk -v d="$base" '$2 == d { c++ } END { print c + 0 }' "$DUMP")"; \
                if [ "$refs" -eq 0 ]; then \
                    rm -f "$lib"; \
                    changed=1; \
                fi; \
            done; \
        done; \
        # Strip de símbolos de depuración: binarios y librerías
        strip --strip-unneeded "$BINDIR/Soundtable" "$BINDIR/soundtable-tracker"; \
        find "$LIBDIR" -name '*.so*' -exec strip --strip-unneeded {} +; \
        du -sh /AppDir; \
        ls "$LIBDIR" | wc -l

    # Surgery de binding: Ubuntu compila sus librerías con -z relro -z now —
    # full RELRO mete .got.plt dentro de PT_GNU_RELRO (read-only después de
    # las relocs) y BIND_NOW resuelve todas las JUMP_SLOT al cargar. Con eso
    # cualquier referencia colgante aborta el load y la poda agresiva era
    # inviable (fixpoint: 240/248 libs forzadas). Dos parches por ELF:
    #  1) limpiar DF_BIND_NOW/DF_1_NOW => binding lazy: las refs colgantes
    #     solo fallan si una ruta viva las invoca — y las rutas vivas (cámara
    #     mjpeg/yuyv, imshow, FluidSynth-null, zip/curl) nunca invocan los
    #     codecs ni los backends podados.
    #  2) tirar PT_GNU_RELRO => glibc deja las páginas del GOT writables y el
    #     resolver lazy no segmenta al escribir (sin esto: SIGSEGV en la
    #     primera llamada PLT, probado con libcap).
    # GLOB_DAT y DT_VERNEED siguen siendo eager (independientes del flag) y
    # ya están cubiertos por los seeds que se quedan. Bonus: menos relocs al
    # cargar => arranque más rápido.
    RUN set -eux; \
        LIBDIR=/AppDir/usr/lib; \
        BINDIR=/AppDir/usr/bin; \
        echo 'aW1wb3J0IHN0cnVjdCwgc3lzCgojIFVidW50dSBidWlsZHMgaXRzIGxpYnMgd2l0aCAteiByZWxybyAteiBub3c6IGZ1bGwgUkVMUk8gbWVyZ2VzIC5nb3QucGx0CiMgaW50byAuZ290IGluc2lkZSBQVF9HTlVfUkVMUk8gKHJlYWQtb25seSBhZnRlciByZWxvY2F0aW9uKSwgYW5kIEJJTkRfTk9XCiMgcmVzb2x2ZXMgZXZlcnkgSlVNUF9TTE9UIGF0IGxvYWQgdGltZS4gRWl0aGVyIGFsb25lIGJyZWFrcyBhZ2dyZXNzaXZlCiMgcHJ1bmluZzogZGFuZ2xpbmcgbGF6eSByZWZzIGFib3J0IHRoZSBsb2FkIChCSU5EX05PVyksIGFuZCBsYXp5IHdyaXRlcyB0bwojIFJFTFJPLWNvdmVyZWQgc2xvdHMgc2VnZmF1bHQuIFNvOiBjbGVhciBERl9CSU5EX05PVy9ERl8xX05PVyAobGF6eSBiaW5kaW5nKQojIEFORCBkcm9wIFBUX0dOVV9SRUxSTyAoZ2xpYmMgdGhlbiBsZWF2ZXMgdGhlIEdPVCBwYWdlcyB3cml0YWJsZSkuCmRlZiBwYXRjaChwYXRoKToKICAgIGRhdGEgPSBieXRlYXJyYXkob3BlbihwYXRoLCAicmIiKS5yZWFkKCkpCiAgICBpZiBkYXRhWzo0XSAhPSBiIlx4N2ZFTEYiIG9yIGRhdGFbNF0gIT0gMjoKICAgICAgICByZXR1cm4gInNraXAiCiAgICBlX3Bob2ZmID0gc3RydWN0LnVucGFja19mcm9tKCI8USIsIGRhdGEsIDB4MjApWzBdCiAgICBlX3BoZW50c2l6ZSA9IHN0cnVjdC51bnBhY2tfZnJvbSgiPEgiLCBkYXRhLCAweDM2KVswXQogICAgZV9waG51bSA9IHN0cnVjdC51bnBhY2tfZnJvbSgiPEgiLCBkYXRhLCAweDM4KVswXQogICAgY2hhbmdlZCA9IFtdCiAgICByZWxyb19kb25lID0gRmFsc2UKICAgIGZvciBpIGluIHJhbmdlKGVfcGhudW0pOgogICAgICAgIG9mZiA9IGVfcGhvZmYgKyBpICogZV9waGVudHNpemUKICAgICAgICBpZiBzdHJ1Y3QudW5wYWNrX2Zyb20oIjxJIiwgZGF0YSwgb2ZmKVswXSA9PSAweDY0NzRlNTUyOgogICAgICAgICAgICBzdHJ1Y3QucGFja19pbnRvKCI8SSIsIGRhdGEsIG9mZiwgMCkKICAgICAgICAgICAgcmVscm9fZG9uZSA9IFRydWUKICAgIGR5bl9vZmYgPSBOb25lCiAgICBmb3IgaSBpbiByYW5nZShlX3BobnVtKToKICAgICAgICBvZmYgPSBlX3Bob2ZmICsgaSAqIGVfcGhlbnRzaXplCiAgICAgICAgaWYgc3RydWN0LnVucGFja19mcm9tKCI8SSIsIGRhdGEsIG9mZilbMF0gPT0gMjoKICAgICAgICAgICAgZHluX29mZiA9IHN0cnVjdC51bnBhY2tfZnJvbSgiPFEiLCBkYXRhLCBvZmYgKyA4KVswXQogICAgICAgICAgICBkeW5fc2l6ZSA9IHN0cnVjdC51bnBhY2tfZnJvbSgiPFEiLCBkYXRhLCBvZmYgKyAzMilbMF0KICAgICAgICAgICAgYnJlYWsKICAgIGlmIGR5bl9vZmYgaXMgbm90IE5vbmU6CiAgICAgICAgZm9yIGkgaW4gcmFuZ2UoZHluX3NpemUgLy8gMTYpOgogICAgICAgICAgICBkbyA9IGR5bl9vZmYgKyBpICogMTYKICAgICAgICAgICAgdGFnLCB2YWwgPSBzdHJ1Y3QudW5wYWNrX2Zyb20oIjxRUSIsIGRhdGEsIGRvKQogICAgICAgICAgICBpZiB0YWcgPT0gMzAgYW5kIHZhbCAmIDB4ODoKICAgICAgICAgICAgICAgIHN0cnVjdC5wYWNrX2ludG8oIjxRIiwgZGF0YSwgZG8gKyA4LCB2YWwgJiB+MHg4KQogICAgICAgICAgICAgICAgY2hhbmdlZC5hcHBlbmQoIkRUX0ZMQUdTIikKICAgICAgICAgICAgZWxpZiB0YWcgPT0gMHg2RkZGRkZGQiBhbmQgdmFsICYgMHgxOgogICAgICAgICAgICAgICAgc3RydWN0LnBhY2tfaW50bygiPFEiLCBkYXRhLCBkbyArIDgsIHZhbCAmIH4weDEpCiAgICAgICAgICAgICAgICBjaGFuZ2VkLmFwcGVuZCgiRFRfRkxBR1NfMSIpCiAgICBpZiBjaGFuZ2VkIG9yIHJlbHJvX2RvbmU6CiAgICAgICAgd2l0aCBvcGVuKHBhdGgsICJyK2IiKSBhcyBmOgogICAgICAgICAgICBmLndyaXRlKGRhdGEpCiAgICByZXR1cm4gKCJSRUxSTyIgaWYgcmVscm9fZG9uZSBlbHNlICIiKSArICgiKyIgKyAiLCIuam9pbihjaGFuZ2VkKSBpZiBjaGFuZ2VkIGVsc2UgIiIpCgpmb3IgcCBpbiBzeXMuYXJndlsxOl06CiAgICB0cnk6CiAgICAgICAgciA9IHBhdGNoKHApCiAgICAgICAgaWYgciBub3QgaW4gKCJza2lwIiwgIiIpOgogICAgICAgICAgICBwcmludChmIntwfToge3J9IikKICAgIGV4Y2VwdCBFeGNlcHRpb24gYXMgZToKICAgICAgICBwcmludChmIntwfTogRVJST1Ige2V9IiwgZmlsZT1zeXMuc3RkZXJyKQo=' | base64 -d > /tmp/cleardt.py; \
        python3 /tmp/cleardt.py \
            $(find "$LIBDIR" -name '*.so*') \
            "$BINDIR/Soundtable" \
            "$BINDIR/soundtable-tracker"

    # Smoke test: el loader debe resolver NEEDED/VERNEED y las relocs eager
    # de ambos binarios antes de empaquetar. soundtable-tracker --version
    # no necesita display. Soundtable corre bajo xvfb con timeout: la ruta
    # GUI (carga de proyecto -> new_fluid_settings -> enumeración de
    # dispositivos del driver SDL2) solo se ejercita con X, y ahí es donde
    # una ref lazy colgante revienta en runtime — sin display el proceso
    # muere antes de llegar y el test daría falsos negativos. Lo que importa
    # es que no haya errores de símbolos.
    RUN /AppDir/AppRun --tracker --version && \
        /AppDir/AppRun --tracker --help | grep -q -- '--viewer'
    RUN set -eux; \
        out="$(xvfb-run -a timeout 15 /AppDir/AppRun 2>&1 || true)"; \
        printf '%s\n' "$out" | head -n 5; \
        if printf '%s\n' "$out" | grep -qE "symbol lookup error|relocation error"; then \
            printf '%s\n' "$out"; \
            false; \
        fi

    # Exportamos el árbol AppDir completo (ya procesado y con smoke test) como
    # artefacto local: build/AppDir arranca en el host vía AppRun sin pasar por
    # el empaquetado.
    SAVE ARTIFACT /AppDir AS LOCAL build/AppDir


# Target AppImage: empaqueta el AppDir procesado por +appdir en un AppImage
# zstd listo para publicar. Solo descarga appimagetool y genera el squashfs:
# el ensamblado pesado (linuxdeploy, poda, cirugía, smoke test) ocurrió en
# +appdir y se hereda íntegro por FROM.
appimage:
    FROM +appdir

    # appimagetool como AppImage (APPIMAGE_EXTRACT_AND_RUN se hereda de +appdir).
    RUN curl -L https://github.com/AppImage/appimagetool/releases/download/continuous/appimagetool-x86_64.AppImage -o /usr/local/bin/appimagetool && \
        chmod +x /usr/local/bin/appimagetool

    # appimagetool/AppImageUpdate
    ARG APP_VERSION
    ARG APPIMAGE_UPDATE_INFORMATION="gh-releases-zsync|duhow|soundtable|latest|Soundtable-*-x86_64.AppImage.zsync"

    # Exclusiones de mksquashfs (documentación de las librerías copiadas)
    RUN printf 'usr/share/doc\n' > /tmp/appimage-exclude.txt

    RUN set -eux; \
        DEFAULT_VERSION="$(cat /tmp/version.txt 2>/dev/null || echo dev)"; \
        VERSION="${APP_VERSION:-${DEFAULT_VERSION}}"; \
        UPDATE_INFORMATION="${APPIMAGE_UPDATE_INFORMATION}"; \
        VERSION="${VERSION}" /usr/local/bin/appimagetool \
            --comp zstd \
            --exclude-file /tmp/appimage-exclude.txt \
            -u "${UPDATE_INFORMATION}" /AppDir Soundtable-x86_64.AppImage

    # Exportamos el AppImage como artefacto local
    SAVE ARTIFACT Soundtable-x86_64.AppImage AS LOCAL build/Soundtable-x86_64.AppImage


test:
    FROM +sync-mtimes

    COPY tests ./tests

    RUN --mount=type=cache,target=/root/.cache/ccache,sharing=locked \
        --mount=type=cache,target=/opt/soundtable/build-tests,sharing=locked \
        --mount=type=cache,target=/opt/soundtable/.srcstate,sharing=locked \
        find tests -type f \
            -exec sh -c '\
                for f do \
                    h="$(sha1sum "$f")"; h="${h%% *}"; \
                    pf=".srcstate/$f"; \
                    if [ ! -f "$pf" ] || [ "$(cat "$pf")" != "$h" ]; then \
                        touch "$f"; \
                        mkdir -p "$(dirname "$pf")"; \
                        printf "%s" "$h" > "$pf"; \
                    fi; \
                done' sh {} + && \
        mkdir -p build-tests && cd build-tests && \
        cmake -G Ninja \
            -DCMAKE_BUILD_TYPE=Debug \
            -DSOUNDTABLE_BUILD_TESTS=ON \
            -DCMAKE_C_COMPILER_LAUNCHER=ccache \
            -DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
            .. && \
        cmake --build . --config Debug -- -j$(nproc) && \
        ctest --output-on-failure
