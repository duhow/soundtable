#!/bin/sh
# Bucle de iteración rápida: compila con earthly y deja los binarios nuevos
# dentro del árbol AppDir ya ensamblado (build/AppDir), sin reimplementar el
# empaquetado. El host no tiene las librerías del binario: AppRun las resuelve
# vía LD_LIBRARY_PATH sobre build/AppDir/usr/lib.
#
# Uso:
#   tools/refresh-appdir.sh              # compila + refresca build/AppDir
#   tools/refresh-appdir.sh -- [args...] # además ejecuta build/AppDir/AppRun
#
# Si el conjunto de dependencias del binario cambia (librería nueva), el
# guarda de ldd avisa y hay que re-ensamblar con `earthly +appdir`.
set -eu

cd "$(dirname "$0")/.."

if [ ! -x build/AppDir/AppRun ]; then
    echo "build/AppDir no existe: ejecuta 'earthly +appdir' primero." >&2
    exit 1
fi

earthly +build

cp build/Soundtable build/AppDir/usr/bin/Soundtable
cp build/soundtable-tracker build/AppDir/usr/bin/soundtable-tracker

# Guarda barata de deriva de dependencias: todo NEEDED de ambos binarios debe
# resolverse dentro del árbol AppDir (o en el host, para libc y derivados).
for binary in Soundtable soundtable-tracker; do
    deps="$(LD_LIBRARY_PATH=build/AppDir/usr/lib ldd "build/AppDir/usr/bin/$binary" 2>&1 || true)"
    if printf '%s\n' "$deps" | grep -q "not found"; then
        printf '%s\n' "$deps" | grep "not found" >&2
        echo "Dependencias nuevas sin ensamblar: ejecuta 'earthly +appdir'." >&2
        exit 1
    fi
done

if [ "${1-}" = "--" ]; then
    shift
    exec build/AppDir/AppRun "$@"
fi