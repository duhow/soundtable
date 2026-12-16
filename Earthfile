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
            ladspa-sdk \
            unzip \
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
            libwebkit2gtk-4.1-dev \
            libgtk-3-dev \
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
        ccache -s 2>&1 | grep -iE "hit|miss|cachedir" || true

    # Exportamos los binarios al host como artefactos locales.
    SAVE ARTIFACT dist/Soundtable AS LOCAL build/Soundtable
    SAVE ARTIFACT dist/soundtable-tracker AS LOCAL build/soundtable-tracker


# Target AppImage: genera un AppImage con todas las dependencias necesarias

appimage:
    FROM +base-system

    # Herramientas adicionales necesarias para crear AppImage (incluye ImageMagick para redimensionar el icono)
    RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
        --mount=type=cache,target=/var/lib/apt,sharing=locked \
        apt-get update && \
        apt-get install -y --no-install-recommends \
            curl \
            file \
            ca-certificates \
            libzip4 \
            libfluidsynth3 \
            libopencv-core4.5d \
            libopencv-highgui4.5d \
            libopencv-videoio4.5d \
            appstream

    # Descargamos linuxdeploy y appimagetool como AppImages
    RUN curl -L https://github.com/linuxdeploy/linuxdeploy/releases/download/continuous/linuxdeploy-x86_64.AppImage -o /usr/local/bin/linuxdeploy && \
        chmod +x /usr/local/bin/linuxdeploy && \
        curl -L https://github.com/AppImage/AppImageKit/releases/download/continuous/appimagetool-x86_64.AppImage -o /usr/local/bin/appimagetool && \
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

    RUN set -eux; \
        DEFAULT_VERSION="$(cat /tmp/version.txt 2>/dev/null || echo dev)"; \
        VERSION="${APP_VERSION:-${DEFAULT_VERSION}}"; \
        UPDATE_INFORMATION="${APPIMAGE_UPDATE_INFORMATION}"; \
        VERSION="${VERSION}" /usr/local/bin/appimagetool -u "${UPDATE_INFORMATION}" /AppDir Soundtable-x86_64.AppImage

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
