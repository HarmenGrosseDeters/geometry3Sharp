#!/bin/bash
# measurement only: the open sheet at UTM on net48, at the commit checked out in $LIB. 0: volume 0.29, 1: another
cd "$HARNESS"; rm -rf obj bin
if ! dotnet build a.csproj -c Release -v q --nologo -p:Lib="$LIB" > build.log 2>&1; then grep " error " build.log | sort -u | head -5; exit 125; fi
./bin/Release/net48/geometry3Sharp.Tests.exe > out.txt; cat out.txt
echo "AT $(git -C "$LIB" log -1 --format='%h %s')"
grep -qE "^utm .* vol 0\.29" out.txt
