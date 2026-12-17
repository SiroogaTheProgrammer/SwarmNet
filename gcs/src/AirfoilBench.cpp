#include "AirfoilBench.h"

#include "Plate.h"
#include "Py.h"
#include "Theme.h"

#include <QDesktopServices>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QLabel>
#include <QLineEdit>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSplitter>
#include <QTextBrowser>
#include <QUrl>
#include <QVBoxLayout>
#include <algorithm>

using namespace theme;

namespace {
QPushButton *cmdButton(const QString &text, const char *kind = "command") {
    auto *b = new QPushButton(text);
    b->setProperty("kind", kind);
    return b;
}
QPolygonF polygon(const QJsonArray &pts) {
    QPolygonF p;
    for (const QJsonValue &v : pts) {
        const QJsonArray xy = v.toArray();
        p << QPointF(xy.at(0).toDouble(), xy.at(1).toDouble());
    }
    return p;
}
QString num(double v) { return QString::number(v, 'g', 6); }
}  // namespace

// ---------------------------------------------------------------- view

AirfoilView::AirfoilView(QWidget *parent) : QWidget(parent) { setMinimumHeight(220); }

void AirfoilView::setProfile(const QPolygonF &top, const QPolygonF &bottom, const QString &label) {
    top_ = top;
    bottom_ = bottom;
    label_ = label;
    update();
}

void AirfoilView::clear() {
    top_.clear();
    bottom_.clear();
    label_.clear();
    update();
}

void AirfoilView::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF area = QRectF(rect()).adjusted(28, 36, -28, -36);
    if (top_.size() < 2 || bottom_.size() < 2) {
        p.setPen(kDim);
        p.setFont(ui(11));
        p.drawText(rect(), Qt::AlignCenter, tr("Open an airfoil .dat file to see its profile"));
        return;
    }
    const QRectF box = top_.boundingRect().united(bottom_.boundingRect());
    if (box.width() <= 0) return;
    // equal axes, so the section keeps its real thickness; y up
    const double s = std::min(area.width() / box.width(), area.height() / std::max(box.height(), box.width() * 0.05));
    const QPointF c = area.center(), bc = box.center();
    auto map = [&](const QPointF &q) { return QPointF(c.x() + (q.x() - bc.x()) * s, c.y() - (q.y() - bc.y()) * s); };
    auto path = [&](const QPolygonF &poly) {
        QPainterPath pp(map(poly.first()));
        for (int i = 1; i < poly.size(); ++i) pp.lineTo(map(poly[i]));
        return pp;
    };

    // chord line, leading edge to trailing edge
    p.setPen(QPen(kLine, 1, Qt::DashLine));
    p.drawLine(map(top_.first()), map(top_.last()));
    // the closed section, faintly filled
    QPainterPath shape = path(top_);
    for (int i = bottom_.size() - 1; i >= 0; --i) shape.lineTo(map(bottom_[i]));
    shape.closeSubpath();
    p.fillPath(shape, QColor(kAcid.red(), kAcid.green(), kAcid.blue(), 28));
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(kAcid, 2));
    p.drawPath(path(top_));
    p.setPen(QPen(kSuccess, 2));
    p.drawPath(path(bottom_));
    // points, small, so the file's spacing is visible
    p.setPen(Qt::NoPen);
    p.setBrush(kBone);
    for (const QPolygonF *poly : {&top_, &bottom_})
        for (const QPointF &q : *poly) p.drawEllipse(map(q), 1.6, 1.6);
    // the shared leading-edge point
    p.setBrush(kWarn);
    p.drawEllipse(map(top_.first()), 4, 4);

    p.setFont(ui(10));
    p.setPen(kAcid);
    p.drawText(QPointF(area.left(), 22), tr("— top (%1 points)").arg(top_.size()));
    p.setPen(kSuccess);
    p.drawText(QPointF(area.left() + 170, 22), tr("— bottom (%1 points)").arg(bottom_.size()));
    p.setPen(kWarn);
    p.drawText(QPointF(area.left() + 360, 22), tr("● leading edge"));
    p.setPen(kDim);
    p.drawText(QRectF(rect()).adjusted(28, 0, -28, -10), Qt::AlignBottom | Qt::AlignRight, label_);
}

// ---------------------------------------------------------------- bench

AirfoilBench::AirfoilBench(QWidget *parent) : QWidget(parent) {
    openBtn_ = cmdButton(tr("OPEN .DAT…"), "primary");
    connect(openBtn_, &QPushButton::clicked, this, &AirfoilBench::chooseFile);
    file_ = new QLabel(tr("no file"));
    file_->setObjectName(QStringLiteral("dim"));
    scale_ = new QDoubleSpinBox;
    scale_->setRange(0.001, 1e6);
    scale_->setDecimals(3);
    scale_->setValue(1.0);
    scale_->setPrefix(tr("SCALE × "));
    scale_->setToolTip(tr("Multiplies every coordinate. The .dat has a chord of 1, so a 200 mm chord in a part "
                          "drawn in millimetres is a scale of 200."));
    connect(scale_, &QDoubleSpinBox::valueChanged, this, &AirfoilBench::preview);
    outDir_ = new QLineEdit;
    outDir_->setPlaceholderText(tr("folder for the curve files (default: next to the .dat)"));
    browseBtn_ = cmdButton(tr("FOLDER…"));
    connect(browseBtn_, &QPushButton::clicked, this, &AirfoilBench::chooseFolder);
    exportBtn_ = cmdButton(tr("EXPORT CURVES"), "primary");
    exportBtn_->setEnabled(false);
    connect(exportBtn_, &QPushButton::clicked, this, &AirfoilBench::exportCurves);
    status_ = new QLabel(tr("Open an airfoil coordinate file (.dat, e.g. from airfoiltools.com). It is split at the "
                            "leading edge into a top and a bottom curve, scaled, and written as two .txt files that "
                            "SolidWorks imports with Insert → Curve → Curve Through XYZ Points."));
    status_->setObjectName(QStringLiteral("dim"));
    status_->setWordWrap(true);
    status_->setTextInteractionFlags(Qt::TextBrowserInteraction);
    status_->setOpenExternalLinks(false);
    connect(status_, &QLabel::linkActivated, this, [](const QString &link) { QDesktopServices::openUrl(QUrl(link)); });
    view_ = new AirfoilView;
    info_ = new QTextBrowser;
    info_->setFrameShape(QFrame::NoFrame);
    info_->viewport()->setAutoFillBackground(false);
    info_->setFont(ui(10.5));
    info_->document()->setDefaultStyleSheet(QStringLiteral("td { padding: 3px 12px 3px 0; } .dim { color: %1; }").arg(kDim.name()));

    auto *bar = new QHBoxLayout;
    bar->addWidget(openBtn_);
    bar->addWidget(file_, 1);
    bar->addWidget(scale_);
    auto *bar2 = new QHBoxLayout;
    bar2->addWidget(outDir_, 1);
    bar2->addWidget(browseBtn_);
    bar2->addWidget(exportBtn_);
    auto *split = new QSplitter(Qt::Vertical);
    split->addWidget(view_);
    split->addWidget(info_);
    split->setSizes({520, 200});
    auto *plate = new Plate(tr("Airfoils · .dat → SolidWorks curves"));
    plate->body()->addLayout(bar);
    plate->body()->addLayout(bar2);
    plate->body()->addWidget(status_);
    plate->body()->addWidget(split, 1);
    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->addWidget(plate);
}

void AirfoilBench::chooseFile() {
    const QString start = path_.isEmpty() ? QDir::homePath() : QFileInfo(path_).absolutePath();
    const QString path = QFileDialog::getOpenFileName(this, tr("Open an airfoil"), start,
                                                      tr("Airfoil coordinates (*.dat *.txt);;All files (*)"));
    if (!path.isEmpty()) openFile(path);
}

void AirfoilBench::chooseFolder() {
    const QString start = !outDir_->text().isEmpty() ? outDir_->text()
                          : path_.isEmpty()          ? QDir::homePath()
                                                     : QFileInfo(path_).absolutePath();
    const QString dir = QFileDialog::getExistingDirectory(this, tr("Folder for the curve files"), start);
    if (!dir.isEmpty()) outDir_->setText(dir);
}

void AirfoilBench::openFile(const QString &path, double scale, const QString &outDir) {
    path_ = QFileInfo(path).absoluteFilePath();
    if (!outDir.isEmpty()) outDir_->setText(outDir);
    if (scale > 0) {
        const QSignalBlocker block(scale_);  // one preview, not two
        scale_->setValue(scale);
    }
    file_->setText(QFileInfo(path_).fileName());
    file_->setToolTip(path_);
    preview();
}

void AirfoilBench::preview() {
    if (!path_.isEmpty()) run(false);
}

void AirfoilBench::exportCurves() {
    if (!path_.isEmpty()) run(true);
}

void AirfoilBench::run(bool write) {
    const int id = ++request_;
    QStringList args{QStringLiteral("dat"), path_, QStringLiteral("--scale"), QString::number(scale_->value(), 'g', 10)};
    const QString out = outDir_->text().trimmed();
    if (!out.isEmpty()) args << QStringLiteral("--out") << QDir(out).absolutePath();
    if (!write) args << QStringLiteral("--dry-run");
    status_->setText(write ? tr("Writing the curves…") : tr("Reading %1…").arg(QFileInfo(path_).fileName()));
    exportBtn_->setEnabled(false);
    py::json(this, QStringLiteral("swarmnet.design"), args, [this, id, write](const QJsonDocument &doc, const QString &err) {
        if (id != request_) return;  // a newer file or scale replaced this one
        if (!err.isEmpty()) {
            view_->clear();
            info_->clear();
            status_->setText(tr("Could not read this file: %1").arg(err.left(300).toHtmlEscaped()));
            return;
        }
        const QJsonObject d = doc.object();
        showResult(d);
        exportBtn_->setEnabled(true);
        if (write) {
            const QString dir = QFileInfo(d.value(QStringLiteral("top")).toObject().value(QStringLiteral("file")).toString()).absolutePath();
            status_->setText(tr("Wrote both curves to <a href=\"%1\">%2</a>. In SolidWorks: Insert → Curve → Curve Through "
                                "XYZ Points → Browse, once for each file (values are in the part's units).")
                                 .arg(QUrl::fromLocalFile(dir).toString(), dir.toHtmlEscaped()));
        } else {
            status_->setText(tr("Check the split below, set the scale, then EXPORT CURVES."));
        }
    });
}

void AirfoilBench::showResult(const QJsonObject &d) {
    const QJsonObject top = d.value(QStringLiteral("top")).toObject();
    const QJsonObject bottom = d.value(QStringLiteral("bottom")).toObject();
    const QPolygonF t = polygon(top.value(QStringLiteral("points")).toArray());
    const QPolygonF b = polygon(bottom.value(QStringLiteral("points")).toArray());
    const QString name = d.value(QStringLiteral("name")).toString();
    const double chord = d.value(QStringLiteral("chord")).toDouble();
    view_->setProfile(t, b, tr("%1 · chord %2").arg(name, num(chord)));
    const bool written = d.value(QStringLiteral("written")).toBool();
    auto row = [](const QString &k, const QString &v) {
        return QStringLiteral("<tr><td class=dim>%1</td><td>%2</td></tr>").arg(k, v);
    };
    QString html = QStringLiteral("<table>");
    html += row(tr("name"), name.toHtmlEscaped());
    html += row(tr("scale"), num(d.value(QStringLiteral("scale")).toDouble()));
    html += row(tr("chord"), num(chord));
    html += row(tr("thickness"), QString::number(100 * d.value(QStringLiteral("thickness")).toDouble(), 'f', 1) + QStringLiteral(" %"));
    html += row(written ? tr("top, written") : tr("top, will write"),
                tr("%1 <span class=dim>(%2 points)</span>").arg(top.value(QStringLiteral("file")).toString().toHtmlEscaped()).arg(t.size()));
    html += row(written ? tr("bottom, written") : tr("bottom, will write"),
                tr("%1 <span class=dim>(%2 points)</span>").arg(bottom.value(QStringLiteral("file")).toString().toHtmlEscaped()).arg(b.size()));
    html += QStringLiteral("</table>");
    info_->setHtml(html);
}
