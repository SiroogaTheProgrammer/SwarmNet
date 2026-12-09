#pragma once
// Verifies a self-update of the ground-control app before it is installed.
//
// A release is a manifest.json next to the binary:
//   {"version": "0.2.0", "file": "swarmnet-gcs-0.2.0", "sha256": "<hex>", "signature": "<base64>"}
// The signature is Ed25519 over  "swarmnet-gcs|<version>|<sha256>"  by the release key
// (tools/sign_release.py keygen; published with tools/gcs_publish.py). The app only installs
// a build that is signed, matches its hash, and is strictly newer (no downgrade).

#include <QByteArray>
#include <QJsonObject>
#include <QString>

struct UpdateCheck {
    bool ok = false;
    QString version;
    QString file;
    QString reason;  // why it was refused, or "" when ok
};

namespace update {
QByteArray manifestMessage(const QString &version, const QString &sha256Hex);
bool verifyEd25519(const QByteArray &publicKey32, const QByteArray &signature, const QByteArray &message);
int compareVersions(const QString &a, const QString &b);  // <0, 0, >0
// Checks the manifest itself (signature, newer version). The binary's hash is checked by verifyBinary.
UpdateCheck checkManifest(const QJsonObject &manifest, const QByteArray &publicKey32, const QString &current);
bool verifyBinary(const QByteArray &binary, const QJsonObject &manifest);
}  // namespace update
