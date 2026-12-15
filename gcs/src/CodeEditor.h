#pragma once
// Distraction-free SwarmNet code editor: solid opaque dark surface (no moving backdrop behind
// code), one clean collapsible Explorer with scope switcher & file filter (hiding build/cache
// clutter), current-line highlight, refined syntax highlighting, and a collapsible output drawer.

#include <QPlainTextEdit>
#include <QProcess>
#include <QWidget>

class QComboBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QTreeWidget;
class QTreeWidgetItem;

class CodeArea : public QPlainTextEdit {
    Q_OBJECT
public:
    explicit CodeArea(QWidget *parent = nullptr);
    int gutterWidth() const;
    void paintGutter(QPaintEvent *e);

protected:
    void resizeEvent(QResizeEvent *e) override;
    void keyPressEvent(QKeyEvent *e) override;

private:
    void highlightCurrentLine();
    QWidget *gutter_;
};

class CodeEditor : public QWidget {
    Q_OBJECT
public:
    explicit CodeEditor(QWidget *parent = nullptr);
    ~CodeEditor() override;
    bool maybeSave();
    void showFolder(const QString &dir);  // focus the explorer on this folder
    void openFile(const QString &path) { open(path); }

signals:
    void restartBackendRequested();

private:
    void rebuildTree();
    void open(const QString &path);
    bool save();
    void updateHeader();
    void runTool(const QString &title, const QStringList &args);

    QWidget *sidebar_ = nullptr;
    QComboBox *scope_ = nullptr;
    QLineEdit *filter_ = nullptr;
    QTreeWidget *tree_ = nullptr;
    CodeArea *edit_ = nullptr;
    QPlainTextEdit *console_ = nullptr;
    QLabel *file_ = nullptr;
    QPushButton *filesBtn_ = nullptr;
    QPushButton *saveBtn_ = nullptr;
    QPushButton *testBtn_ = nullptr;
    QPushButton *lintBtn_ = nullptr;
    QPushButton *scenarioBtn_ = nullptr;
    QPushButton *restartBtn_ = nullptr;
    QPushButton *outputBtn_ = nullptr;
    QString rootDir_;
    QString path_;
    QProcess proc_;
};
