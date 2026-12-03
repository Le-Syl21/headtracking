#!/usr/bin/env bash
# sign-scripts.sh FILE...: Authenticode-sign PowerShell scripts in place, with
# the Certum cloud key through ssign's PKCS#11 module and jsign.
#
# Not osslsigncode: through OpenSSL's `pkcs11` engine it crashes inside RSA_sign
# on Ubuntu 24.04 with OpenSSL older than 3.0.13-0ubuntu3.17 (LP #2158304).
# Needs CERTUM_EMAIL and CERTUM_OTP, Java, opensc and osslsigncode (to verify).
set -euo pipefail
SSIGN=v0.1.11
JSIGN=7.5
JSIGN_SHA256=602a51c3545a6dc4fb99bd2ea7152b26d1345916d0c93ddfbd5936cb735af91c
W=$(mktemp -d)
trap 'rm -rf "$W"' EXIT

curl -fsSL "https://github.com/Le-Syl21/ssign/releases/download/$SSIGN/ssign-pkcs11-linux-x86_64.tar.gz" | tar xz -C "$W"
curl -fsSL -o "$W/inter.der" "https://raw.githubusercontent.com/Le-Syl21/ssign/$SSIGN/ssign-core/src/certs/ccsca2021.der"
curl -fsSL -o "$W/jsign.jar" "https://github.com/ebourg/jsign/releases/download/$JSIGN/jsign-$JSIGN.jar"
echo "$JSIGN_SHA256  $W/jsign.jar" | sha256sum -c -

MODULE="$W/libssign_pkcs11.so"
pkcs11-tool --module "$MODULE" --list-objects --type cert > "$W/objects"
label=$(sed -n 's/^ *label: *//p' "$W/objects" | head -1)
[ -n "$label" ] || { echo "::error::no certificate in the PKCS#11 module"; exit 1; }
pkcs11-tool --module "$MODULE" --read-object --type cert --label "$label" -o "$W/leaf.der" > /dev/null
openssl x509 -inform DER -in "$W/leaf.der" -out "$W/leaf.pem"
openssl x509 -inform DER -in "$W/inter.der" -out "$W/inter.pem"
openssl crl2pkcs7 -nocrl -certfile "$W/leaf.pem" -certfile "$W/inter.pem" -outform DER -out "$W/chain.p7b"
printf 'name = ssign\nlibrary = %s\n' "$MODULE" > "$W/pkcs11.cfg"

for f in "$@"; do
  java -jar "$W/jsign.jar" --storetype PKCS11 --keystore "$W/pkcs11.cfg" --storepass "" \
    --alias "$label" --certfile "$W/chain.p7b" --alg SHA-256 \
    --tsaurl http://time.certum.pl/ --tsmode RFC3161 "$f"
  grep -q "SIG # Begin signature block" "$f"
  out=$(osslsigncode verify "$f" 2>&1) || true
  echo "$out"
  for bad in MISMATCH "Timestamp is not available"; do
    if grep -q "$bad" <<< "$out"; then echo "::error::$f: $bad"; exit 1; fi
  done
  grep -q "Signature verification: ok" <<< "$out" || { echo "::error::$f: signature verification failed"; exit 1; }
done
