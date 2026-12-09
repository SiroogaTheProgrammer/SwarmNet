#pragma once
// RFC 6238 time-based one-time codes (HMAC-SHA1, 30 s, 6 digits) - the same codes the
// SwarmNet ground station checks. Used to fill the code field from a *demo* account's
// secret; with real accounts the operator types the code from an authenticator app.

#include <QByteArray>
#include <QString>

namespace totp {
QByteArray base32Decode(const QString &secret);
QString code(const QString &secret, qint64 unixTime);
}  // namespace totp
