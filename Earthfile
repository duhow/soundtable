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
#  - ccache montado como cache mount: los objetos de JUCE/terceros que no
#    cambian se recuperan sin recompilar.
#  - Directorio de build persistente (cache mount): cmake/ninja hacen builds
#    incrementales de verdad, solo se recompilan los TUs modificados.
#    +sync-mtimes garantiza que los mtimes reflejen cambios de contenido.
#  - Los binarios se copian a dist/ (dentro de la imagen, fuera del mount)
#    porque SAVE ARTIFACT no ve el contenido de un cache mount.

build:
    FROM +sync-mtimes

    # Versión calculada desde los tags de git por el stage version-info:
    # fuente única de verdad compartida con los metadatos del AppImage.
    COPY +version-info/version.txt ./version.txt

    RUN --mount=type=cache,target=/root/.cache/ccache,sharing=locked \
        --mount=type=cache,target=/opt/soundtable/build,sharing=locked \
        mkdir -p build dist && \
        cd build && \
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


# Target AppImage: genera un AppImage con todas las dependencias necesarias

appimage:
    FROM +base-system

    # Herramientas y librerías de runtime necesarias para crear el AppImage:
    #  - linuxdeploy/appimagetool: curl, file, ca-certificates.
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

    # Descargamos linuxdeploy y appimagetool como AppImages
    RUN curl -L https://github.com/linuxdeploy/linuxdeploy/releases/download/continuous/linuxdeploy-x86_64.AppImage -o /usr/local/bin/linuxdeploy && \
        chmod +x /usr/local/bin/linuxdeploy && \
        curl -L https://github.com/AppImage/appimagetool/releases/download/continuous/appimagetool-x86_64.AppImage -o /usr/local/bin/appimagetool && \
        chmod +x /usr/local/bin/appimagetool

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

    # appimagetool/AppImageUpdate
    ARG APP_VERSION
    ARG APPIMAGE_UPDATE_INFORMATION="gh-releases-zsync|duhow|soundtable|latest|Soundtable-*-x86_64.AppImage.zsync"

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
        --mount=type=cache,target=/opt/soundtable/build,sharing=locked \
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
        mkdir -p build && cd build && \
        cmake -G Ninja \
            -DCMAKE_BUILD_TYPE=Debug \
            -DSOUNDTABLE_BUILD_TESTS=ON \
            -DCMAKE_C_COMPILER_LAUNCHER=ccache \
            -DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
            .. && \
        cmake --build . --config Debug -- -j$(nproc) && \
        ctest --output-on-failure
