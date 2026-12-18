#pragma once
#include <QHash>
#include <QPointer>
#include <functional>
// DESIGN → 3D · CAD: the full 3-D model of a fleet design (or a synthesis result) in a CAD
// viewport, with live parametric editing. Every edit patches the revision's TOML text, which
// `python -m swarmnet.design mesh --stdin --analyse` re-meshes and re-analyses (~0.25 s), so the
// numbers beside the model are the real aerodynamics of what you see. Saving writes the next
// revision; an existing revision is never changed.

#include <QJsonObject>
#include <QWidget>

class QComboBox;
class QDoubleSpinBox;
class QFormLayout;
class QLabel;
class QPushButton;
class QSlider;
class QTextBrowser;
class QTimer;
class QTreeWidget;
class QTreeWidgetItem;
class QVBoxLayout;
class Viewer3D;

class CadStudio : public QWidget {
    Q_OBJECT
public:
    explicit CadStudio(QWidget *parent = nullptr);
    void setFleetDir(const QString &dir) { fleetDir_ = dir; }
    void setModels(const QStringList &codes);  // from `list`
    void open(const QString &code, int revision = 0);
    // An unsaved model (a synthesis result): viewable and editable, saved under a code name.
    void openText(const QString &toml, const QString &label);
    // Play a flight action in 3D: {"surfaces": {name: deg}, "motors": {name or ref: 0..1},
    // "motor_parts": {ref: part}}. Surface names may be CAD part names or the electronics'
    // ("wing aileron (L)"); everything not named returns to neutral. Eased over 0.4 s.
    void playAction(const QJsonObject &action);
    QString resolvePart(const QString &name) const;  // a CAD part name for `name`, or empty
    // The same, for model `code`: opens it first when another is shown.
    void playActionFor(const QString &code, const QJsonObject &action);
    // Replay a six-degree-of-freedom run (`fly --json`: t, series alt v alpha phi theta psi
    // elevator aileron rudder throttle, events) on the model in real time: the aircraft turns
    // about its CG, its surfaces and props move, and near the ground it comes down onto the
    // floor grid. `title` heads the clock line. Holds the last frame 2 s, then levels.
    void replayFlight(const QJsonObject &run, const QString &title);
    void stopReplay();
    bool replaying() const;
    // The aircraft on screen, edits included: what the workbench's other steps analyse and fly.
    QString currentToml() const { return patched(); }
    QString code() const { return code_; }
    int revision() const { return revision_; }
    QString label() const { return label_; }
    bool edited() const { return dirty_; }
    QString displayName() const;  // "FWX rev 2", "FWX rev 2 · edited", "synthesis #1 · unsaved"
    // Lay out landing gear (tricycle, taildragger or none) on model `code` (empty: the one
    // on screen, edits kept); opens it first when another is shown. Unsaved until Save.
    void layoutGearFor(const QString &code, const QString &kind, int revision = 0);
    // The same for `configure` (--add KIND, --remove N, --vh/--vv, --margin PCT).
    void configureFor(const QString &code, const QStringList &args, int revision = 0);
    // In the workbench the shared aircraft bar picks the model; hide this page's own picker.
    void setPickerVisible(bool on);

signals:
    void savedRevision(const QString &code, int revision);
    // "Balance" in the tools pill: the model as it stands now, edits included
    void balanceRequested(const QString &toml, const QString &label);
    // a model was opened, or an edit re-meshed: the aircraft on screen is now currentToml()
    void aircraftChanged();

private:
    void loadModel();
    void buildEditors(const QJsonObject &model);
    void remesh();
    void showMesh(const QJsonObject &mesh, bool keepCamera);
    void fillParts();
    void showPart(const QString &name);
    void showAnalysis();
    void save();
    void exportAs(const QString &kind);
    void setDirty(bool on);
    QString patched() const;
    // Swap the [[gear]] for a laid-out one (`gear --stdin --layout KIND`): kind tricycle,
    // taildragger or none. The edits made so far are kept; Reset brings back pristine_.
    void layoutGear(const QString &kind);
    // Change the configuration (`configure --stdin ARGS`: --add KIND, --remove N, --vh/--vv,
    // --margin PCT), or tune it when ARGS start with "tune" (`tune --stdin --objective X`),
    // on the aircraft as edited; `busy` is the status line meanwhile.
    void configure(const QStringList &args, const QString &busy);
    // A new working text (edits folded in): rebuild the editors from it and re-mesh.
    void adoptText(const QString &toml, bool dirty, bool showGear = false);
    // run `op` on model `code` once its text is here (now, if it is on screen already)
    void whenLoaded(const QString &code, int revision, std::function<void()> op);
    std::function<void()> pendingOp_;  // waiting for the requested model's text
    bool opening_ = false;  // open() asked for a model whose text has not come back yet
    class QScrollArea *editorScroll_ = nullptr;
    QPointer<QWidget> gearSection_;  // the editors' landing-gear heading

    QString fleetDir_, code_, label_, original_;
    QString pristine_;  // the text as opened, before any layout
    QString configNotes_;  // what the last configuration change did (shown under the analysis)
    int revision_ = 0;
    QJsonObject mesh_;
    QHash<QString, double> shownDefl_;  // the surface angles on screen now (for easing)
    QPointer<class QVariantAnimation> actionAnim_;
    QJsonObject pendingAction_;  // played once the requested model has meshed
    QTimer *replayTimer_ = nullptr;
    QJsonObject replay_;
    QString replayTitle_;
    qint64 replayStartMs_ = 0;
    void replayFrame();
    QPushButton *actionsBtn_ = nullptr;
    // editor state: (table header, occurrence, key) -> spin box / combo
    struct Edit {
        QString header;
        int occurrence;
        QString key;
        QDoubleSpinBox *spin = nullptr;
        QComboBox *combo = nullptr;
        double initial = 0;
        QString initialText;
        double scale = 1;  // shown = stored x scale (a wheel in mm, stored in m)
    };
    QVector<Edit> edits_;
    int request_ = 0;
    bool dirty_ = false, loading_ = false;

    QComboBox *model_, *rev_;
    QVBoxLayout *editorBox_;
    QWidget *editors_ = nullptr;
    QPushButton *reset_, *save_;
    QLabel *status_;
    Viewer3D *view_;
    QPushButton *modeBtn_[3], *sectionBtn_, *markersBtn_, *wiringBtn_ = nullptr;
    QComboBox *sectionAxis_;
    QSlider *sectionPos_, *deflect_;
    QLabel *deflectLabel_;
    QTreeWidget *parts_;
    QTextBrowser *props_, *numbers_;
    QTimer *debounce_;
    QStringList airfoils_;
};
