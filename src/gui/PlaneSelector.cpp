#include "PlaneSelector.hpp"
#include <QtConcurrent>
namespace studio {
namespace {
struct Response {
    J doc;
    QString error;
};
void put(Canvas *c, QPixmap pix) {
    c->region = {};
    c->base = pix;
    c->sc.setSceneRect(pix.rect());
    c->fit();
    c->viewport()->update();
}
QString label(const J &v) {
    return QString::fromStdString(v.get<string>());
}
QString why(const J &r) {
    const static std::map<string, QString> reasons{
        {"sparse_roi", "区域点数不足"},       {"missing_board", "未检出靶标"},
        {"poor_board_pose", "图像残差过大"},  {"ambiguous_board_pose", "图像姿态歧义"},
        {"ambiguous_planes", "多个候选待选"}, {"no_size_consistent_plane", "没有合格平面"}};
    auto reason = r.at("reason").get<string>();
    if (reasons.count(reason))
        return reasons.at(reason);
    return reason.empty() ? (r.at("lidar").at("assisted").get<bool>() ? "人工辅助" : "自动候选")
                          : label(r.at("reason"));
}
} // namespace
PlaneSelector::PlaneSelector(QWidget *parent) : QDialog(parent) {
    resize(1180, 680);
    setWindowTitle("雷达与相机    /    静态靶标提取");
    auto layout = new QVBoxLayout(this);
    auto bar = new QHBoxLayout;
    layout->addLayout(bar);
    auto title = new QLabel("静态标定板");
    title->setObjectName("brand");
    bar->addWidget(title);
    bar->addStretch();
    load = new QPushButton("打开配置 / 提取记录…");
    bar->addWidget(load);
    save = new QPushButton("保存提取记录…");
    bar->addWidget(save);
    cancel = new QPushButton("取消");
    bar->addWidget(cancel);
    auto body = new QHBoxLayout;
    layout->addLayout(body, 1);
    poses = new QListWidget;
    poses->setMinimumWidth(228);
    poses->setObjectName("planeGroups");
    body->addWidget(poses, 1);
    auto panel = new QVBoxLayout;
    body->addLayout(panel, 4);
    auto controls = new QHBoxLayout;
    panel->addLayout(controls);
    controls->addWidget(new QLabel("原始曝光   /   板角点"));
    controls->addStretch();
    axis = new QComboBox;
    axis->addItems({"XY   俯视", "XZ   正视", "YZ   侧视"});
    controls->addWidget(axis);
    reset = new QPushButton("恢复自动提取");
    reset->setObjectName("planeReset");
    controls->addWidget(reset);
    auto views = new QSplitter;
    panel->addWidget(views, 1);
    photo = new Canvas;
    cloud = new Canvas;
    cloud->setObjectName("planeCloud");
    cloud->canSelect = true;
    views->addWidget(photo);
    views->addWidget(cloud);
    auto line = new QHBoxLayout;
    panel->addLayout(line);
    choices = new QComboBox;
    line->addWidget(choices, 1);
    confirm = new QPushButton("确认此平面");
    confirm->setObjectName("planeConfirm");
    line->addWidget(confirm);
    metrics = new QLabel;
    metrics->setWordWrap(true);
    metrics->setStyleSheet("background:#143443;color:#94e4dc;padding:12px");
    metrics->setMinimumHeight(78);
    panel->addWidget(metrics);
    status = new QLabel("导入静态多姿态记录，求解组和留出组须独立。");
    layout->addWidget(status);
    connect(load, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getOpenFileName(this, "打开提取配置或 lc.json", {}, "JSON (*.json)");
        if (!path.isEmpty())
            open(path);
    });
    connect(save, &QPushButton::clicked, this, [this] {
        auto path = QFileDialog::getSaveFileName(this, "保存到新目录", "planes");
        if (path.isEmpty())
            return;
        try {
            Job job;
            lc::save(doc, fs::u8path(path.toStdString()), job);
            status->setText("已保存并校验   " + path);
        } catch (const std::exception &e) {
            status->setText(QString::fromUtf8(e.what()));
        }
    });
    connect(poses, &QListWidget::currentRowChanged, this, [this] { inspect(); });
    connect(choices, &QComboBox::currentIndexChanged, this, [this] { render(); });
    connect(axis, &QComboBox::currentIndexChanged, this, [this] { render(); });
    connect(confirm, &QPushButton::clicked, this, [this] { updateSelection(true); });
    connect(reset, &QPushButton::clicked, this, [this] { updateSelection(false); });
    cloud->selectRegion = [this](QRect box) {
        if (box.width() >= 3 && box.height() >= 3)
            updateSelection(false, box);
    };
    connect(cancel, &QPushButton::clicked, this, [this] {
        if (token)
            token->cancel = true;
    });
    refresh();
}
PlaneSelector::~PlaneSelector() {
    if (token)
        token->cancel = true;
}
void PlaneSelector::refresh() {
    bool have = !token && !doc.empty();
    load->setEnabled(!token);
    cancel->setVisible(bool(token));
    save->setEnabled(have);
    poses->setEnabled(have);
    axis->setEnabled(have);
    choices->setEnabled(have && choices->count());
    confirm->setEnabled(choices->isEnabled() && !scan.points.empty());
    cloud->canSelect = have && !scan.points.empty();
    reset->setEnabled(cloud->canSelect);
}
void PlaneSelector::open(QString path) {
    if (token)
        return;
    try {
        auto src = fs::u8path(path.toStdString());
        auto cfg = J::parse(bytes(src));
        if (cfg.value("task", "") == "lc_extract") {
            auto data = lc::load(src.parent_path());
            base = fs::u8path(data.at("input_root").get<string>());
            doc = std::move(data);
            populate(0);
        } else {
            base = src.parent_path();
            doc = {};
            poses->clear();
            run(std::move(cfg), -1);
        }
    } catch (const std::exception &e) {
        status->setText(QString::fromUtf8(e.what()));
    }
    refresh();
}
void PlaneSelector::run(J cfg, int row) {
    token = std::make_shared<Job>();
    refresh();
    status->setText("正在从图像和原始点云提取标定板…");
    auto watch = new QFutureWatcher<Response>(this);
    connect(watch, &QFutureWatcher<Response>::finished, this, [this, row, watch] {
        auto r = watch->result();
        watch->deleteLater();
        token.reset();
        if (!r.error.isEmpty())
            status->setText(r.error);
        else if (row < 0) {
            doc = std::move(r.doc);
            populate(0);
        } else {
            auto &before = doc["groups"][row], &after = r.doc["groups"][0];
            if (before.at("image_sha256") != after.at("image_sha256") ||
                before.at("cloud_sha256") != after.at("cloud_sha256"))
                status->setText("原始文件已变化，请重新导入。");
            else {
                doc["valid"] = doc.at("valid").get<int>() - int(before.contains("inliers")) +
                               int(after.contains("inliers"));
                before = std::move(after);
                doc["request"]["groups"][row] = r.doc["request"]["groups"][0];
                populate(row);
            }
        }
        refresh();
    });
    watch->setFuture(QtConcurrent::run([cfg = std::move(cfg), root = base, job = token] {
        try {
            return Response{lc::extract(cfg, root, *job), {}};
        } catch (const Cancelled &) {
            return Response{{}, "已取消"};
        } catch (const std::exception &e) {
            return Response{{}, QString::fromUtf8(e.what())};
        }
    }));
}
void PlaneSelector::populate(int i) {
    {
        QSignalBlocker lock(poses);
        poses->clear();
        for (auto &g : doc.at("groups"))
            poses->addItem(label(g.at("id")) + (g.at("split") == "fit" ? "  求解   " : "  留出   ") + why(g));
        poses->setCurrentRow(i);
    }
    inspect();
}
void PlaneSelector::inspect() {
    int i = poses->currentRow();
    scan = {};
    put(photo, {});
    put(cloud, {});
    metrics->clear();
    {
        QSignalBlocker lock(choices);
        choices->clear();
    }
    refresh();
    if (i < 0)
        return;
    try {
        auto &g = doc.at("groups").at(i);
        auto path = base / fs::u8path(g.at("image").get<string>());
        auto raw = bytes(path);
        if (digest(raw) != g.at("image_sha256"))
            throw std::runtime_error("图像摘要不匹配");
        QPixmap pix;
        if (!pix.loadFromData(reinterpret_cast<const uchar *>(raw.data()), raw.size()))
            throw std::runtime_error("图像解码失败");
        status->setText(
            "按住 Shift 在点云上拖选区域重新提取    ·    滚轮缩放，双击复位    ·    橙色为当前候选");
        if (!g.contains("camera")) {
            put(photo, pix);
            metrics->setText(why(g));
            return;
        }
        {
            QPainter painter(&pix);
            painter.setPen(QPen(QColor("#42ffd1"), 4));
            for (auto &p : g.at("camera").at("corners"))
                painter.drawEllipse(QPointF(p.at("uv")[0].get<double>(), p.at("uv")[1].get<double>()), 6.,
                                    6.);
        }
        put(photo, pix);
        path = base / fs::u8path(g.at("cloud").get<string>());
        if (digest(bytes(path)) != g.at("cloud_sha256"))
            throw std::runtime_error("点云摘要不匹配");
        Job job;
        auto spec = doc.at("request").at("groups").at(i).value("reader", J{{"format", "pcd"}});
        spec["id"] = g.at("id");
        decodeCloud(spec, path, job, [this](ScanInput &&s) { scan = std::move(s); });
        auto &l = g.at("lidar");
        {
            QSignalBlocker lock(choices);
            for (auto &c : l.at("candidates"))
                choices->addItem(QString("候选 %1   ·   %2 点   ·   平面 RMS %3 mm")
                                     .arg(choices->count() + 1)
                                     .arg(c.at("points").get<int>())
                                     .arg(1000 * c.at("rms_m").get<double>(), 0, 'f', 2));
            if (l.at("selected").is_number())
                choices->setCurrentIndex(l.at("selected").get<int>());
        }
        render();
    } catch (const std::exception &e) {
        scan = {};
        status->setText(QString::fromUtf8(e.what()));
    }
    refresh();
}
void PlaneSelector::render() {
    if (scan.points.empty())
        return;
    auto &g = doc.at("groups").at(poses->currentRow());
    auto &l = g.at("lidar");
    int j = choices->currentIndex(), a = axis->currentIndex() == 2 ? 1 : 0,
        b = axis->currentIndex() == 0 ? 1 : 2;
    pixels = 480. / (g.at("camera").at("d").get<double>() + 3.);
    QImage buf(1000, 1000, QImage::Format_RGB32);
    buf.fill(QColor("#0e1c29"));
    auto pixel = [&](V p) { return QPoint(qRound(500 + pixels * p[a]), qRound(500 - pixels * p[b])); };
    for (auto &p : scan.points) {
        if (!(norm(p.xyz) < 1.e4))
            continue;
        auto k = pixel(p.xyz);
        if (buf.rect().contains(k))
            buf.setPixel(k, qRgb(86, 143, 165));
    }
    QString detail = QString("%1   ·   图像 RMS %2 px    ·    裁剪后 %3 / %4 点    ·    %5 个聚类")
                         .arg(why(g))
                         .arg(g.at("camera").at("rms_px").get<double>(), 0, 'f', 3)
                         .arg(l.at("cropped").get<int>())
                         .arg(l.at("input").get<int>())
                         .arg(l.at("clusters").get<int>());
    {
        QPainter p(&buf);
        p.setPen(QPen(QColor("#8fe6d4"), 3));
        p.drawLine(480, 500, 520, 500);
        p.drawLine(500, 480, 500, 520);
        if (j >= 0) {
            auto &c = l.at("candidates").at(j);
            p.setPen(QPen(QColor("#ffb34e"), 5));
            for (auto &id : c.at("inlier_rows"))
                p.drawPoint(pixel(scan.points.at(id.get<size_t>()).xyz));
            detail += QString("\n%1 × %2 m    ·    轮廓覆盖 %3%    ·    保存选择 %4")
                          .arg(c.at("extent_m")[0].get<double>(), 0, 'f', 3)
                          .arg(c.at("extent_m")[1].get<double>(), 0, 'f', 3)
                          .arg(100 * c.at("coverage").get<double>(), 0, 'f', 1)
                          .arg(l.at("selected").is_number() ? QString::number(l.at("selected").get<int>() + 1)
                                                            : "待确认");
        } else
            detail += "\n" + QString::fromStdString(l.at("rejections").dump());
    }
    metrics->setText(detail);
    put(cloud, QPixmap::fromImage(buf));
}
void PlaneSelector::updateSelection(bool choose, QRect box) {
    if (token || scan.points.empty())
        return;
    int i = poses->currentRow();
    auto cfg = doc.at("request");
    auto item = cfg.at("groups").at(i);
    item.erase("candidate");
    if (choose)
        item["candidate"] = choices->currentIndex();
    else if (box.isEmpty())
        item.erase("roi");
    else {
        int a = axis->currentIndex() == 2 ? 1 : 0, b = axis->currentIndex() == 0 ? 1 : 2;
        auto roi = item.value("roi", vector<double>{-1.e4, -1.e4, -1.e4, 1.e4, 1.e4, 1.e4});
        roi[a] = (box.left() - 500) / pixels;
        roi[3 + a] = (box.right() - 500) / pixels;
        roi[b] = (500 - box.bottom()) / pixels;
        roi[3 + b] = (500 - box.top()) / pixels;
        item["roi"] = roi;
    }
    cfg["groups"] = J::array({item});
    run(std::move(cfg), i);
}
} // namespace studio
