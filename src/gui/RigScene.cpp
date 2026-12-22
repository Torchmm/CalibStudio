#include "RigScene.hpp"
#include "export/RigIO.hpp"
#include "rig/RigGeometry.hpp"
namespace studio {
class RigScene::Viewport final : public QWidget {
    QPoint last;
    double yaw = .35, pitch = -.35, zoom = 1;

  public:
    J poses;
    QString reference;
    void mousePressEvent(QMouseEvent *e) override { last = e->pos(); }
    void mouseMoveEvent(QMouseEvent *e) override {
        auto d = e->pos() - last;
        last = e->pos();
        yaw += .01 * d.x();
        pitch = std::clamp(pitch + .01 * d.y(), -1.5, 1.5);
        update();
    }
    void wheelEvent(QWheelEvent *e) override {
        zoom = std::clamp(zoom * std::pow(1.12, e->angleDelta().y() / 120.), .25, 8.);
        update();
    }
    void mouseDoubleClickEvent(QMouseEvent *) override {
        yaw = .35;
        pitch = -.35;
        zoom = 1;
        update();
    }
    void paintEvent(QPaintEvent *) override {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.fillRect(rect(), QColor("#091522"));
        if (poses.empty())
            return;
        V center{};
        for (auto &m : poses)
            center += rig::decode(m).t();
        center /= double(poses.size());
        double radius = .001;
        for (auto &m : poses)
            radius = std::max(radius, norm(rig::decode(m).t() - center));
        auto view = Pose({pitch, 0, 0}, {}).rot() * Pose({0, yaw, 0}, {}).rot();
        auto project = [&](V x) {
            auto d = view * (x - center);
            double scale = zoom * .35 * std::min(width(), height()) / (radius + .22 * d[2]);
            return QPointF(width() / 2. + d[0] * scale, height() / 2. + d[1] * scale);
        };
        painter.setPen(QPen(QColor("#193145"), 1));
        for (int i = -8; i <= 8; i++) {
            painter.drawLine(project(center + V(i * .2, .5, -1.6) * radius),
                             project(center + V(i * .2, .5, 1.6) * radius));
            painter.drawLine(project(center + V(-1.6, .5, i * .2) * radius),
                             project(center + V(1.6, .5, i * .2) * radius));
        }
        for (auto &[id, m] : poses.items()) {
            auto pose = rig::decode(m);
            auto point = [&](V v) { return project(pose.t() + pose.rot() * v * radius); };
            auto origin = point({});
            auto name = QString::fromStdString(id);
            QColor color(name == reference ? "#45e6be" : "#85b8ef");
            painter.setPen(QPen(color, 1.8));
            QPolygonF box;
            for (auto v : {V(-.21, -.13, .35), V(.21, -.13, .35), V(.21, .13, .35), V(-.21, .13, .35)}) {
                box << point(v);
                painter.drawLine(origin, point(v));
            }
            painter.setBrush(Qt::NoBrush);
            painter.drawPolygon(box);
            painter.setBrush(color);
            painter.drawEllipse(origin, 4, 4);
            painter.drawText(origin + QPointF(-14, -14), name);
            for (int i = 0; i < 3; i++) {
                V axis{};
                axis[i] = i == 2 ? .64 : .3;
                painter.setPen(QPen(QColor(i == 0 ? "#ff817a" : i == 1 ? "#62de92" : "#549bff"), 2.5));
                painter.drawLine(origin, point(axis));
                painter.drawText(point(axis), QString("XYZ").mid(i, 1));
            }
        }
    }
};
RigScene::RigScene(QWidget *parent, const J &solution) : QDialog(parent), bundle(solution) {
    setWindowTitle("机架坐标与相机对导出");
    resize(1130, 680);
    auto layout = new QVBoxLayout(this);
    layout->setContentsMargins(16, 16, 16, 16);
    layout->setSpacing(10);
    auto bar = new QHBoxLayout;
    layout->addLayout(bar);
    auto title = new QLabel("机架坐标");
    title->setObjectName("brand");
    bar->addWidget(title);
    bar->addStretch();
    auto selector = [&](QString caption, QString id) {
        bar->addWidget(new QLabel(caption));
        auto box = new QComboBox;
        bar->addWidget(box);
        box->setObjectName(id);
        for (auto &[name, p] : bundle.at("poses").items())
            box->addItem(QString::fromStdString(name));
        return box;
    };
    reference = selector("参考", "sceneRef");
    from = selector("从", "sceneFrom");
    to = selector("到", "sceneTo");
    reference->setCurrentText(QString::fromStdString(bundle.at("reference").get<string>()));
    to->setCurrentIndex(1);
    summary = new QLabel;
    summary->setWordWrap(true);
    summary->setTextFormat(Qt::PlainText);
    summary->setStyleSheet("background:#173442;color:#a0f2df;padding:10px;border-radius:4px");
    layout->addWidget(summary);
    auto body = new QHBoxLayout;
    layout->addLayout(body, 1);
    scene = new Viewport;
    body->addWidget(scene, 3);
    matrix = new QPlainTextEdit;
    matrix->setReadOnly(true);
    matrix->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    body->addWidget(matrix, 2);
    auto foot = new QHBoxLayout;
    layout->addLayout(foot);
    foot->addWidget(
        new QLabel("拖动旋转   ·   滚轮缩放   ·   双击复位   ·   蓝色 Z 为光轴，线框示意相机朝向"));
    foot->addStretch();
    copy = new QPushButton("复制相对矩阵");
    save = new QPushButton("导出机架与相机对…");
    save->setObjectName("saveTransforms");
    foot->addWidget(copy);
    foot->addWidget(save);
    for (auto box : {reference, from, to})
        connect(box, &QComboBox::currentIndexChanged, this, [this] { refresh(); });
    connect(copy, &QPushButton::clicked, this, [this] {
        auto pair = rigExport(bundle, reference->currentText().toStdString(),
                              from->currentText().toStdString(), to->currentText().toStdString());
        QApplication::clipboard()->setText(QString::fromStdString(pair.at("pair").at("matrix").dump()));
    });
    connect(save, &QPushButton::clicked, this, [this] {
        auto dest = QFileDialog::getSaveFileName(this, "输入新目录名，保存 transforms.json");
        if (dest.isEmpty())
            return;
        try {
            Job job;
            exportTransforms(rigExport(bundle, reference->currentText().toStdString(),
                                       from->currentText().toStdString(), to->currentText().toStdString()),
                             fs::u8path(dest.toStdString()), job);
            QMessageBox::information(this, "导出成功", dest + "/transforms.json");
        } catch (const std::exception &e) {
            QMessageBox::warning(this, "导出失败", QString::fromUtf8(e.what()));
        }
    });
    refresh();
}
void RigScene::refresh() {
    bool valid = from->currentText() != to->currentText();
    copy->setEnabled(valid);
    save->setEnabled(valid);
    scene->reference = reference->currentText();
    scene->poses = changeReference(bundle, scene->reference.toStdString()).at("poses");
    scene->update();
    matrix->clear();
    if (!valid) {
        summary->setText("请选择两台不同的相机");
        return;
    }
    auto out = rigExport(bundle, scene->reference.toStdString(), from->currentText().toStdString(),
                         to->currentText().toStdString());
    auto &pair = out.at("pair");
    summary->setText(QString("%1    ·    %2 → %3    ·    基线 %4 mm    ·    %5")
                         .arg(bundle.at("mode") == "dataset_review" ? "图集复现，名义尺度" : "待实机复核",
                              from->currentText(), to->currentText())
                         .arg(pair.at("baseline_m").get<double>() * 1000, 0, 'f', 3)
                         .arg(pair.at("direct_support") == true ? "存在直接共视" : "经图派生"));
    QStringList lines = {"所选相机对    /    平移单位 m"};
    for (auto &row : pair.at("matrix")) {
        QStringList fields;
        for (auto &v : row)
            fields << QString("%1").arg(v.get<double>(), 10, 'f', 6);
        lines << fields.join("  ");
    }
    lines << "" << "光心坐标    /    相对于 " + scene->reference + "，单位 m";
    for (auto &[name, m] : scene->poses.items()) {
        auto t = rig::decode(m).t();
        lines
            << QString::fromStdString(name)
            << QString("   %1     %2     %3").arg(t[0], 0, 'f', 6).arg(t[1], 0, 'f', 6).arg(t[2], 0, 'f', 6);
    }
    matrix->setPlainText(lines.join("\n"));
}
} // namespace studio
