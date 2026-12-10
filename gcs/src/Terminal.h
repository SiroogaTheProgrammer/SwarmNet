#pragma once
// The console: the app's main interface. It is drawn by the app, not a system terminal, so its
// scrollback holds more than text: every command answers with a "block" that can be a live map,
// a fleet table with battery bars, charts and a planform from the vortex lattice, a logbook
// timeline, a test run that ends in a big PASSED / FAILED. Effects (CRT scanlines, vignette,
// phosphor glow, typewriter text) can be turned off with `fx off`.
//
// Full-screen it is the whole window (TERMINAL mode); in GUI mode it hides, and F12 drops it in
// along the bottom. Typed commands reach every area (`help`); in AGENT mode plain text goes to a
// local language model that uses the same commands as tools, and acting waits for a y/n here.

#include <QColor>
#include <QPointer>
#include <QStringList>
#include <QWidget>
#include <functional>

class QLabel;
class QListWidget;
class QLineEdit;
class QPushButton;
class QScrollArea;
class QVBoxLayout;
class QTimer;
namespace theme {
class DisplayLabel;
}

class Terminal : public QWidget {
    Q_OBJECT
public:
    explicit Terminal(QWidget *parent = nullptr);

    void print(const QString &text, const QColor &color);  // a text block (one or more lines)
    void print(const QString &text);
    void printHtml(const QString &html);
    void echo(const QString &line, bool agent);  // what the operator typed
    // A rich block: any widget, with an optional title bar. Returns its frame (to remove later).
    QWidget *addBlock(QWidget *content, const QString &title = QString(), QWidget *slot = nullptr);
    // A place in the scrollback, kept for a block that arrives later (so slow answers stay in order).
    QWidget *reserve();
    void askConfirm(const QString &what, std::function<void(bool)> answer, const QString &title = QString());
    struct Command {
        QString name, args, help;  // "goto", "<ids> <east> <north> [alt A]", "fly there and stay"
    };
    void setCommands(const QList<Command> &commands) { commands_ = commands; }  // the "/" palette
    void setModelState(const QString &text, const QColor &color, bool stoppable);
    bool confirming() const { return bool(confirm_); }
    void setAgentMode(bool on);
    bool agentMode() const { return agent_; }
    void setAgentLabel(const QString &text);
    void setBusy(const QString &what);  // empty = idle
    void setEvent(const QString &text, const QColor &color);
    void setClock(const QString &text);
    void setCompletions(const QStringList &words) { words_ = words; }
    void focusInput();
    void setInput(const QString &text);  // put text in the input line without running it
    void setCollapsed(bool c);
    bool collapsed() const { return collapsed_; }
    void clear();
    void setFullScreen(bool on);
    bool fullScreen() const { return full_; }
    void setEffects(bool on);
    bool effects() const { return fx_; }
    void boot(const QList<QPair<QString, QColor>> &lines);  // banner + lines, one after another

signals:
    void submitted(const QString &line);
    void agentModeChanged(bool on);
    void guiRequested();
    void stopModelRequested();
    void escapePressed();

protected:
    bool eventFilter(QObject *o, QEvent *e) override;
    void resizeEvent(QResizeEvent *e) override;

private:
    void submit();
    void updatePalette();
    void placePalette();
    bool completeFromPalette();
    void append(QWidget *block);
    void scrollToEnd();
    QScrollArea *scroll_;
    QWidget *page_;
    QVBoxLayout *blocks_;
    QLineEdit *in_;
    QLabel *prompt_, *event_, *agentLabel_, *busy_, *modelState_;
    QListWidget *palette_;
    QList<Command> commands_;
    QWidget *row_;
    QPushButton *stopModelBtn_;
    bool paletteHints_ = false;
    QPushButton *manualBtn_, *agentBtn_, *collapseBtn_, *guiBtn_;
    theme::DisplayLabel *clock_;
    QWidget *body_, *overlay_;
    QStringList history_, words_;
    int historyPos_ = 0;
    bool agent_ = false, collapsed_ = false, full_ = false, fx_ = true, follow_ = true;
    std::function<void(bool)> confirm_;
    QPointer<QWidget> confirmBlock_;
};

// A test or tool run inside the console: an animated bar while it runs, the last lines it
// printed, then a big dot-matrix PASSED / FAILED.
class RunBlock : public QWidget {
    Q_OBJECT
public:
    explicit RunBlock(const QString &title, QWidget *parent = nullptr);
    void addLine(const QString &line);
    void finish(bool ok, const QString &summary);
    QSize sizeHint() const override;

protected:
    void paintEvent(QPaintEvent *) override;

private:
    QString title_, summary_;
    QStringList tail_;
    int lines_ = 0, phase_ = 0;
    bool done_ = false, ok_ = false;
    QTimer *anim_;
};

// The fleet as a painted table: state in colour, battery bars, link pips, mode and position.
class FleetTable : public QWidget {
    Q_OBJECT
public:
    explicit FleetTable(QWidget *parent = nullptr);
    struct Row { int id; QString model, state, mode, air; double bat; int hops; double e, n; bool alive; int level; };
    void setRows(const QList<Row> &rows, const QString &header);
    QSize sizeHint() const override;

protected:
    void paintEvent(QPaintEvent *) override;

private:
    QList<Row> rows_;
    QString header_;
};
