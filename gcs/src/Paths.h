#pragma once
// Where things live: the SwarmNet checkout (found by walking up from the binary, or set in
// settings), its Python venv, and the app's own config folder.

#include <QString>

namespace paths {
QString repoRoot();                  // folder containing pyproject.toml and src/swarmnet
void setRepoRoot(const QString &dir);
QString python();                    // <repo>/.venv/bin/python (Windows: .venv/Scripts/python.exe), else python3 (python)
QString configDir();                 // ~/.config/swarmnet-gcs
QString releaseKey();                // <config>/release.key (private, 0600)
QString releasePub();                // <config>/release.pub
}  // namespace paths
