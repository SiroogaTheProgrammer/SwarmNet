#pragma once
// Run SwarmNet's Python tools from the app: one implementation of every calculation (the
// aerodynamics, the fleet checks), the app only shows the result.

#include <QJsonDocument>
#include <QObject>
#include <QStringList>
#include <functional>

namespace py {
// Runs `python -m <module> <args> --json` in the repo; calls `done` with the parsed JSON, or
// with an error text (stderr) when the tool fails or prints something that is not JSON.
void json(QObject *owner, const QString &module, const QStringList &args,
          std::function<void(const QJsonDocument &doc, const QString &error)> done);
}  // namespace py
