#pragma once
// The app draws its own title bar: the window is frameless, the chip strip is the drag area and
// carries the minimise / maximise / close buttons. Moving and resizing are handed to the window
// manager (QWindow::startSystemMove / startSystemResize), so snapping, tiling and Wayland work.
// SWARMNET_NATIVE_FRAME=1, or the setting window/nativeFrame=true, keeps the system title bar.
#include <QList>
#include <QPointer>
#include <QWidget>

class QWindow;

namespace frame {
// True when the window should draw its own frame.
bool customFrame();
}

class WindowButtons : public QWidget {
    Q_OBJECT
public:
    explicit WindowButtons(QWidget *parent = nullptr);
    QSize sizeHint() const override;

protected:
    void paintEvent(QPaintEvent *) override;
    void mouseMoveEvent(QMouseEvent *) override;
    void leaveEvent(QEvent *) override;
    void mousePressEvent(QMouseEvent *) override;
    void mouseReleaseEvent(QMouseEvent *) override;

private:
    int hit(QPointF p) const;  // 0 minimise, 1 maximise, 2 close, -1 none
    QRectF button(int i) const;
    int hover_ = -1, pressed_ = -1;
};

// Watches the top-level window's QWindow: edges resize, the drag widgets move, a double click on
// them toggles maximised.
class WindowFrame : public QObject {
    Q_OBJECT
public:
    WindowFrame(QWidget *window, QList<QWidget *> dragAreas);

protected:
    bool eventFilter(QObject *o, QEvent *e) override;

private:
    Qt::Edges edgesAt(QPoint p) const;
    bool inDragArea(QPoint p) const;
    QWidget *window_;
    QList<QPointer<QWidget>> drag_;
    Qt::Edges cursorEdges_;
};
