#include "MonoWorkspace.hpp"
#include "streams/ImageSource.hpp"
#include "app/Capabilities.hpp"
#include "storage/ProjectStore.hpp"
#include "storage/DependencyGraph.hpp"
#include "storage/RunStore.hpp"
static QString q(const string &s) {
    return QString::fromStdString(s);
}
static QString n(double d, int precision = 3) {
    return QString::number(d, 'f', precision);
}
static QString value(J j, int precision = 3) {
    return j.is_number() ? n(j.get<double>(), precision) : "—";
}
static fs::path pathOf(QString s) {
    return fs::u8path(s.toStdString());
}
static QColor teal("#41dcc2"), gold("#ffbf62"), blue("#67acff"), muted("#98abc2");
Canvas::Canvas() {
    setScene(&sc);
    setDragMode(ScrollHandDrag);
    setTransformationAnchor(AnchorUnderMouse);
    setBackgroundBrush(QColor("#0b1421"));
    setRenderHint(QPainter::SmoothPixmapTransform);
}
void Canvas::wheelEvent(QWheelEvent *e) {
    double d = e->angleDelta().y() > 0 ? 1.2 : 1 / 1.2;
    scale(d, d);
}
void Canvas::fit() {
    fitInView(sc.sceneRect(), Qt::KeepAspectRatio);
}
void Canvas::mouseDoubleClickEvent(QMouseEvent *) {
    fit();
}
void Canvas::mousePressEvent(QMouseEvent *e) {
    if (canSelect && e->button() == Qt::LeftButton && e->modifiers().testFlag(Qt::ShiftModifier)) {
        dragStart = mapToScene(e->pos());
        return;
    }
    if (inspect)
        inspect(mapToScene(e->pos()));
    if (!split)
        QGraphicsView::mousePressEvent(e);
}
void Canvas::mouseMoveEvent(QMouseEvent *e) {
    if (dragStart) {
        region = boundedRegion(e->pos());
        viewport()->update();
        return;
    }
    if (split && e->buttons()) {
        divider = std::clamp(mapToScene(e->pos()).x() / std::max(1, base.width()), 0., 1.);
        viewport()->update();
    } else
        QGraphicsView::mouseMoveEvent(e);
}
QRect Canvas::boundedRegion(QPoint cursor) const {
    auto raw = QRectF(*dragStart, mapToScene(cursor)).normalized().intersected(sc.sceneRect());
    return raw.isEmpty() ? QRect() : raw.toAlignedRect();
}
void Canvas::mouseReleaseEvent(QMouseEvent *e) {
    if (dragStart && e->button() == Qt::LeftButton) {
        auto box = boundedRegion(e->pos());
        dragStart.reset();
        selectRegion(box);
        return;
    }
    QGraphicsView::mouseReleaseEvent(e);
}
void Canvas::drawForeground(QPainter *p, const QRectF &) {
    if (!canSelect || region.isEmpty())
        return;
    p->save();
    QPen pen(gold, 2, dragStart ? Qt::DashLine : Qt::SolidLine);
    pen.setCosmetic(true);
    p->setPen(pen);
    p->setBrush(QColor(255, 191, 98, 20));
    p->drawRect(QRectF(region));
    p->restore();
}
void Canvas::drawBackground(QPainter *p, const QRectF &r) {
    QGraphicsView::drawBackground(p, r);
    p->drawPixmap(0, 0, base);
    if (split && !other.isNull()) {
        int x = int(divider * base.width());
        p->save();
        p->setClipRect(x, 0, base.width() - x, base.height());
        p->drawPixmap(0, 0, other);
        p->restore();
        p->setPen(QPen(teal, 2));
        p->drawLine(x, 0, x, base.height());
    }
}
void Plot::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), QColor("#0d1826"));
    int w = width(), h = height();
    if (mode == 1 && grid.size() == 60) {
        for (int i = 0; i < 60; i++) {
            auto g = grid[i];
            int count = int(g["frames"].size());
            QRectF r((i % 10) * w / 10. + 2, (i / 10) * h / 6. + 2, w / 10. - 4, h / 6. - 4);
            p.setPen(Qt::NoPen);
            p.setBrush(g["valid"] == false ? QColor("#090f19")
                       : count             ? QColor::fromHsv(172, 175, std::min(205, 74 + count * 18))
                                           : QColor("#243347"));
            for (auto &id : g["frames"])
                if (id == selected)
                    p.setPen(QPen(gold, 2));
            p.drawRoundedRect(r, 3, 3);
            p.setPen(Qt::white);
            p.drawText(r, Qt::AlignCenter, count ? QString::number(count) : g["valid"] == false ? "×" : "·");
        }
        return;
    }
    if (ids.empty()) {
        p.setPen(muted);
        p.drawText(rect(), Qt::AlignCenter, "暂无观测");
        return;
    }
    if (mode == 2) {
        R a, b;
        cv::Rodrigues(V(pitch, 0, 0), a);
        cv::Rodrigues(V(0, yaw, 0), b);
        projected.clear();
        double extent = .1;
        for (auto &t : boards)
            extent = std::max(extent, norm(t.t()));
        auto screen = [&](V x) {
            auto d = a * b * x;
            double f = .68 * std::min(w, h) * zoom / extent;
            return QPointF(w * .5 + f * d[0], h * .5 + f * d[1]);
        };
        for (int i = 0; i < int(boards.size()); i++) {
            auto t = boards[i];
            auto rot = t.rot();
            auto pos = t.t();
            if (inverse) {
                rot = rot.t();
                pos = -rot * pos;
            }
            QPolygonF poly;
            double bw = (spec.cols - 1) * spec.step, bh = (spec.rows - 1) * spec.step;
            if (inverse) {
                bw = .14 * extent;
                bh = .09 * extent;
                pos -= rot * V(bw * .5, bh * .5, 0);
            }
            for (auto v : {V(), V(bw, 0, 0), V(bw, bh, 0), V(0, bh, 0)})
                poly << screen(pos + rot * v);
            bool on = ids[i] == selected;
            p.setPen(on ? gold : teal);
            p.setBrush(on ? QColor(255, 180, 80, 130) : QColor(60, 220, 210, 35));
            p.drawPolygon(poly);
            projected.push_back(poly.boundingRect().center());
        }
        p.setPen(muted);
        p.drawText(8, 16, inverse ? "固定板 · 相机位置示意" : "固定相机 · 拖动旋转 · 滚轮缩放");
        return;
    }
    double mx = std::max(.01, *std::max_element(values.begin(), values.end())) * 1.15;
    double dx = double(w) / ids.size();
    for (int i = 0; i < int(ids.size()); i++) {
        double y = (h - 27) * values[i] / mx;
        p.fillRect(QRectF(i * dx + 2, h - 20 - y, std::max(1., dx - 4), std::max(2., y)),
                   ids[i] == selected  ? blue
                   : values[i] > limit ? gold
                                       : teal);
        p.setPen(muted);
        if (dx > 21)
            p.drawText(QRectF(i * dx, h - 20, dx, 20), Qt::AlignCenter,
                       mode == 3 ? QString::number((i + 1) * 20) + "%" : QString::number(i + 1));
    }
    p.setPen(muted);
    p.drawText(4, 13, n(mx / 1.15) + " px");
    if (limit < mx) {
        p.setPen(QPen(gold, 1, Qt::DashLine));
        int y = h - 20 - int((h - 27) * limit / mx);
        p.drawLine(0, y, w, y);
    }
}
void Plot::mousePressEvent(QMouseEvent *e) {
    last = e->pos();
    if (mode == 1) {
        if (grid.empty())
            return;
        auto a = grid[last.x() * 10 / width() + 10 * (last.y() * 6 / height())]["frames"];
        if (a.empty())
            QToolTip::showText(e->globalPosition().toPoint(), "区域无观测，请补拍");
        else
            pick(a[cycle++ % a.size()]);
    } else if (mode == 2) {
        double best = 35;
        int k = -1;
        for (int i = 0; i < int(projected.size()); i++) {
            double d = QLineF(last, projected[i]).length();
            if (d < best) {
                best = d;
                k = i;
            }
        }
        if (k >= 0)
            pick(ids[k]);
    } else if (!ids.empty())
        pick(ids.at(last.x() * ids.size() / width()));
}
void Plot::mouseMoveEvent(QMouseEvent *e) {
    if (mode == 2) {
        yaw += (e->pos().x() - last.x()) * .01;
        pitch += (e->pos().y() - last.y()) * .01;
        last = e->pos();
        update();
    }
}
void Plot::wheelEvent(QWheelEvent *e) {
    zoom *= e->angleDelta().y() > 0 ? 1.15 : .87;
    update();
}

static QSpinBox *spin(int lo, int hi, int v) {
    auto s = new QSpinBox;
    s->setMinimumWidth(48);
    s->setMaximumWidth(84);
    s->setRange(lo, hi);
    s->setValue(v);
    return s;
}
static QPlainTextEdit *pane() {
    auto p = new QPlainTextEdit;
    p->setReadOnly(true);
    return p;
}
static QPushButton *button(QLayout *l, QString s, std::function<void()> f) {
    auto b = new QPushButton(s);
    l->addWidget(b);
    QObject::connect(b, &QPushButton::clicked, b, f);
    return b;
}
static QHBoxLayout *row(QVBoxLayout *l) {
    auto h = new QHBoxLayout;
    l->addLayout(h);
    return h;
}
static QVBoxLayout *panel(QSplitter *s) {
    auto w = new QWidget;
    s->addWidget(w);
    auto l = new QVBoxLayout(w);
    l->setContentsMargins(5, 4, 5, 4);
    return l;
}
Workspace::Workspace(bool embedded) {
    setWindowTitle("CalibStudio   /   单目内参");
    resize(1480, 900);
    setAcceptDrops(!embedded);
    setStyleSheet(R"(
 QWidget{background:#101b29;color:#dce7f7;font:12px "Microsoft YaHei UI";}
 QToolTip{background:#24394d;color:white}
 QSplitter::handle{background:#24364c}
 QPushButton,QSpinBox,QDoubleSpinBox,QComboBox,QTabBar::tab{padding:5px 7px;border-radius:4px;border:1px solid #344962;background:#1a2a3d;}
 QPushButton:hover,QComboBox:hover{border-color:#46cdbd;color:#55e6d2}
 QPushButton:disabled{color:#627488;background:#162333}
 QPushButton#primary:enabled{background:#33cbb5;color:#06252b;font-weight:bold}
 QPushButton#stat{text-align:left;padding:7px 14px;font-size:14px;font-weight:600;background:#162638;color:#c4ddf6}
 QTabBar::tab:selected{background:#193e48;color:#53e3ce;border-color:#288376}
 QListWidget,QTableWidget,QPlainTextEdit,QTabWidget::pane,QScrollArea{background:#0d1826;border:1px solid #25384d;gridline-color:#25384d}
 QListWidget::item{padding:6px 2px;border-bottom:1px solid #223349} QListWidget::item:selected{background:#19404a;color:white}
 QHeaderView::section{background:#213146;color:#b5cde6;padding:4px;border:0}
 QLabel#title{font-weight:600;color:#5de1d0;font-size:14px;padding:4px}
 QScrollBar:vertical{width:10px} QScrollBar::handle{background:#40556c}
 )");
    auto w = new QWidget;
    setCentralWidget(w);
    auto root = new QVBoxLayout(w);
    root->setContentsMargins(8, 6, 8, 4);
    auto bar = row(root);
    auto title = new QLabel("◉  CalibStudio   /   单目内参");
    title->setObjectName("title");
    bar->addWidget(title);
    title->setVisible(!embedded);
    auto menu = new QMenu(this);
    menu->addAction("构建与依赖", this, [this] {
        auto info = studio::capabilities();
        info["dependencies"]["Qt_runtime"] = qVersion();
        QMessageBox::information(this, "CalibStudio · 本机能力", q(info.dump(2)));
    });
    menu->addAction("预检当前模型（自动模式）", this, [this] {
        guard([this] {
            if (!set.finalModel.empty())
                throw std::invalid_argument("留出集已使用，请重新采集。");
            auto r = request;
            r.options = J::object();
            Job token;
            checkFiles(r, token);
            auto plan = studio::inspectMono(r, {id()});
            auto &split = plan.at("split");
            QMessageBox box(this);
            box.setWindowTitle("单目预检");
            box.setText(
                q(id()) +
                QString(" · 待估内参 %1 个\n拟合 %2 帧 · 选模 %3 帧 · 留出 %4 帧\n未启动求解，未打开留出集。")
                    .arg(plan.at("parameters").at(id()).at("estimated").get<int>())
                    .arg(int(split.at("fit").size()))
                    .arg(int(split.at("select").size()))
                    .arg(int(split.at("holdout").size())));
            box.setDetailedText(q(plan.dump(2)));
            box.exec();
        });
    });
    menu->addAction("按 V2 工程快照重跑当前模型", this, [this] { guard([this] { rerunProject(); }); });
    menu->addAction("复制迁移旧工程…", this, [this] {
        auto file = QFileDialog::getOpenFileName(this, "选择 V1 工程", {}, "工程 (*.json)");
        if (file.isEmpty())
            return;
        auto target = QFileDialog::getSaveFileName(this, "新工程目录名（必须尚不存在）");
        if (target.isEmpty())
            return;
        guard([&] {
            studio::migrate(pathOf(file), pathOf(target));
            QMessageBox::information(this, "迁移完成", "原工程未改动。可打开新目录中的 project.json。");
        });
    });
    menu->addAction("检查 V2 工程来源…", this, [this] {
        auto file = QFileDialog::getOpenFileName(this, "选择工程清单", {}, "工程 (*.json)");
        if (file.isEmpty())
            return;
        guard([&] {
            auto report = studio::inspect(pathOf(file));
            QMessageBox box(this);
            box.setWindowTitle("工程来源检查");
            box.setText(QString("已检查 %1 个当前及历史引用，%2 个文件缺失或内容已改变。%3")
                            .arg(report.at("checked_references").get<int>())
                            .arg(int(report.at("issues").size()))
                            .arg(report.at("snapshot_stale").get<bool>() ? "当前结果已过期。" : ""));
            box.setDetailedText(q(report.dump(2)));
            box.exec();
        });
    });
    menu->addAction("归档 V2 工程与原图…", this, [this] {
        auto file = QFileDialog::getOpenFileName(this, "选择工程清单", {}, "工程 (*.json)");
        if (file.isEmpty())
            return;
        guard([&] {
            fs::path reconnect;
            if (!studio::inspect(pathOf(file)).at("sources_ok").get<bool>()) {
                auto root =
                    QFileDialog::getExistingDirectory(this, "原图有变化，请选择重连根目录，将按内容匹配");
                if (root.isEmpty())
                    return;
                reconnect = pathOf(root);
            }
            auto target = QFileDialog::getSaveFileName(this, "新归档目录名（必须尚不存在）");
            if (target.isEmpty())
                return;
            studio::archive(pathOf(file), pathOf(target), reconnect);
            QMessageBox::information(this, "归档完成", "原图已校验并复制，可打开归档目录内的 project.json。");
        });
    });
    projectMenu = button(bar, "工程", [] {});
    projectMenu->setMenu(menu);
    if (!embedded) {
        button(bar, "导入文件夹", [this] {
            auto p = QFileDialog::getExistingDirectory(this);
            if (!p.isEmpty())
                import(pathOf(p), {});
        });
        button(bar, "照片", [this] {
            auto a =
                QFileDialog::getOpenFileNames(this, "导入照片", {}, "照片 (*.jpg *.png *.bmp *.jpeg *.webp)");
            vector<fs::path> v;
            for (auto p : a)
                v.push_back(pathOf(p));
            if (v.size())
                import(v.front().parent_path(), v);
        });
    }
    openBtn = button(bar, "打开", [this] {
        auto p = QFileDialog::getOpenFileName(this, "打开工程", {}, "工程 (*.json)");
        if (!p.isEmpty())
            guard([&] { open(pathOf(p)); });
    });
    saveBtn = button(bar, "保存", [this] {
        auto p = QFileDialog::getSaveFileName(this, "另存工程", "project.json");
        if (!p.isEmpty())
            guard([&] { save(pathOf(p)); });
    });
    undoBtn = button(bar, "撤销", [this] {
        if (!undo.empty()) {
            redo.push_back(request);
            request = undo.back();
            undo.pop_back();
            refresh();
        }
    });
    redoBtn = button(bar, "重做", [this] {
        if (redo.empty())
            return;
        undo.push_back(request);
        request = redo.back();
        redo.pop_back();
        refresh();
    });
    if (!embedded)
        button(bar, "重置", [this] { replaceInput({}, {}); });
    button(bar, "可信度", [this] { guard([this] { checks(); }); });
    versions = button(bar, "版本", [this] { guard([this] { showVersions(); }); });
    versions->setObjectName("versions");
    saveA = button(bar, "保存 A", [this] {
        if (valid()) {
            A = set;
            reference = request;
            refresh();
        }
    });
    restoreA = button(bar, "回滚 A", [this] {
        if (!A.runs.empty()) {
            set = A;
            request = reference;
            undo.clear();
            redo.clear();
            updateBoard();
            refresh();
        }
    });
    bar->addStretch();
    runBtn = button(bar, "自动标定", [this] { guard([&] { start(false); }); });
    runBtn->setObjectName("primary");
    allBtn = button(bar, "全部四模型", [this] { start(true); });
    cancelBtn = button(bar, "取消", [this] {
        ticket.cancel();
        ticket = {};
        busy = false;
        refresh();
        note->setText("已取消 · 保留前次结果");
    });
    exportBtn = button(bar, "导出标定结果", [this] { guard([&] { exportDialog(); }); });
    auto m = row(root);
    for (int i = 0; i < 5; i++) {
        auto b = button(m, "—", [this, i] {
            if (i == 0)
                sort->setCurrentIndex(4);
            if (i == 1)
                tabs->setCurrentIndex(0);
            if (i == 2)
                worst();
            if (i == 3)
                aux->setCurrentIndex(0);
            if (i == 4)
                sort->setCurrentIndex(3);
        });
        b->setObjectName("stat");
        metrics.push_back(b);
    }
    mainSplit = new QSplitter;
    root->addWidget(mainSplit, 1);
    auto l = panel(mainSplit);
    sequence = new QLabel;
    sequence->setTextFormat(Qt::PlainText);
    sequence->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    l->addWidget(sequence);
    sort = new QComboBox;
    sort->addItems({"采集顺序", "误差降序", "仅检测失败", "仅超限", "已停用", "覆盖贡献"});
    l->addWidget(sort);
    list = new QListWidget;
    list->setSelectionMode(QAbstractItemView::ExtendedSelection);
    list->setIconSize({48, 38});
    list->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    l->addWidget(list, 1);
    auto ops = row(l);
    button(ops, "启停选中", [this] { edit(0); });
    button(ops, "恢复全部", [this] { edit(1); });
    button(l, "导入分组 CSV", [this] {
        auto s = QFileDialog::getOpenFileName(this, "采集组", {}, "CSV (*.csv)");
        if (!s.isEmpty())
            work([p = pathOf(s)](Request &r, RunSet &set, Job &j) {
                detect(r, j, {}, true, p);
                set = {};
            });
    });
    info = new QLabel;
    info->setWordWrap(true);
    l->addWidget(info);
    center = new QSplitter(Qt::Vertical);
    mainSplit->addWidget(center);
    upper = new QSplitter;
    center->addWidget(upper);
    auto c = panel(upper);
    auto controls = row(c);
    view = new QComboBox;
    view->addItems({"原图", "角点与投影", "残差箭头", "校正图", "原图 / 校正", "A / B"});
    view->setCurrentIndex(2);
    controls->addWidget(view);
    gain = spin(1, 30, 13);
    gain->setPrefix("× ");
    controls->addWidget(gain);
    button(controls, "适应", [this] { canvas->fit(); });
    button(controls, "1:1", [this] { canvas->resetTransform(); });
    button(controls, "聚焦", [this] { aux->setVisible(!aux->isVisible()); });
    heading = new QLabel;
    c->addWidget(heading);
    canvas = new Canvas;
    c->addWidget(canvas, 1);
    pixel = new QLabel("点击图像检查像素和射线");
    c->addWidget(pixel);
    auto angles = row(c);
    for (auto [label, s] :
         std::initializer_list<std::pair<QString, QSpinBox *>>{{"视场", fov = spin(10, 170, 90)},
                                                               {"偏航", yaw = spin(-180, 180, 0)},
                                                               {"俯仰", pitch = spin(-90, 90, 0)}}) {
        angles->addWidget(new QLabel(label));
        angles->addWidget(s);
    }
    aux = new QTabWidget;
    upper->addWidget(aux);
    grid = new Plot;
    grid->mode = 1;
    aux->addTab(grid, "覆盖");
    orbit = new Plot;
    orbit->mode = 2;
    auto pose = new QWidget;
    auto pl = new QVBoxLayout(pose);
    pl->addWidget(orbit, 1);
    button(pl, "切换固定板 / 相机", [this] {
        orbit->inverse = !orbit->inverse;
        orbit->update();
    });
    aux->addTab(pose, "姿态");
    radial = new Plot;
    radial->mode = 3;
    aux->addTab(radial, "径向");
    tabs = new QTabWidget;
    center->addWidget(tabs);
    bars = new Plot;
    tabs->addTab(bars, "逐帧误差");
    tabs->addTab(solver = pane(), "求解过程");
    tabs->addTab(compare = pane(), "模型对比");
    tabs->addTab(ab = pane(), "A / B");
    tabs->addTab(quality = pane(), "独立验证");
    tabs->addTab(log = pane(), "日志");
    regionTab = new QWidget;
    regionTab->setObjectName("regionTab");
    tabs->addTab(regionTab, "测量区");
    auto regionLayout = new QVBoxLayout(regionTab);
    regionLayout->setContentsMargins(5, 3, 5, 3);
    regionLayout->setSpacing(3);
    auto tools = row(regionLayout);
    tools->addWidget(new QLabel("原图上按住 Shift 拖选  ·  仅统计误差，不改变标定"), 1);
    button(tools, "查看原图", [this] { view->setCurrentIndex(0); });
    clearRegion = button(tools, "清除选区", [this] {
        request.measurement = {};
        showRegion();
    });
    clearRegion->setObjectName("clearRegion");
    auto regionScroll = new QScrollArea;
    regionScroll->setWidgetResizable(true);
    regionLabel = new QLabel;
    regionLabel->setObjectName("regionStats");
    regionLabel->setAlignment(Qt::AlignLeft | Qt::AlignTop);
    regionLabel->setTextFormat(Qt::RichText);
    regionLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    regionLabel->setMargin(3);
    regionScroll->setWidget(regionLabel);
    regionLayout->addWidget(regionScroll);
    canvas->selectRegion = [this](QRect b) {
        if (!b.isEmpty()) {
            request.measurement = cv::Rect(b.x(), b.y(), b.width(), b.height());
            tabs->setCurrentWidget(regionTab);
        }
        showRegion();
    };
    canvas->setToolTip("Shift + 鼠标左键拖选原图测量区");
    auto scroll = new QScrollArea;
    scroll->setMinimumWidth(300);
    scroll->setWidgetResizable(true);
    mainSplit->addWidget(scroll);
    auto side = new QWidget;
    scroll->setWidget(side);
    auto sideL = new QVBoxLayout(side);
    sideL->addWidget(new QLabel("标定板  /  横纵内角点 · 格长 mm"));
    auto spec = row(sideL);
    spec->addWidget(cols = spin(3, 100, 9));
    spec->addWidget(rows = spin(3, 100, 6));
    step = new QDoubleSpinBox;
    step->setDecimals(4);
    step->setRange(.0001, 10000);
    step->setMaximumWidth(92);
    step->setValue(30);
    spec->addWidget(step);
    board = new QLabel;
    sideL->addWidget(board);
    model = new QComboBox;
    model->addItems({"Pinhole + RadTan", "OpenCV Fisheye", "Double Sphere  ·  双球", "EUCM  ·  扩展统一"});
    sideL->addWidget(model);
    params = new QTableWidget(0, 4);
    params->setHorizontalHeaderLabels({"参数", "初始", "结果", "锁"});
    params->verticalHeader()->hide();
    params->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    params->verticalHeader()->setDefaultSectionSize(24);
    params->setMinimumHeight(190);
    sideL->addWidget(params, 1);
    advanced = new QCheckBox("辅助模式 · 编辑初值及锁定项");
    sideL->addWidget(advanced);
    auto inspect = row(sideL);
    corner = spin(0, 53, 0);
    inspect->addWidget(new QLabel("角点 ID"));
    inspect->addWidget(corner);
    button(inspect, "启停点", [this] { edit(2); });
    auto th = row(sideL);
    th->addWidget(new QLabel("超限提示  px"));
    threshold = new QDoubleSpinBox;
    threshold->setRange(.01, 100);
    threshold->setValue(.5);
    th->addWidget(threshold);
    finalBtn = button(sideL, "冻结当前模型 · 最终复核", [this] { start(false, true); });
    button(sideL, "手填预览 · 另存设置", [this] { guard([&] { manualPreview(); }); });
    button(sideL, "加载参数 · 校正新图", [this] {
        guard([&] {
            auto p = QFileDialog::getOpenFileName(this, "参数文件");
            if (p.isEmpty())
                return;
            auto d = J::parse(bytes(pathOf(p)));
            auto file = QFileDialog::getOpenFileName(this, "选择同分辨率照片");
            if (file.isEmpty())
                return;
            loadCamera(d);
            auto im = image(pathOf(file));
            if (d.at("image_size") != J({im.cols, im.rows}))
                throw std::invalid_argument("分辨率不符");
            auto dest = QFileDialog::getSaveFileName(this, "保存校正和掩膜", "corrected.png");
            if (!dest.isEmpty())
                correct(d, pathOf(file), pathOf(dest), fov->value(), yaw->value(), pitch->value());
        });
    });
    uncertaintyBtn = button(sideL, "内参不确定度", [this] {
        if (!valid())
            return;
        guard([this] {
            QDialog dialog(this);
            dialog.setWindowTitle("内参不确定度  /  " + q(id()));
            auto layout = new QVBoxLayout(&dialog);
            auto report = new QTextBrowser;
            report->setHtml(q(uncertaintyHtml(current()->doc)));
            layout->addWidget(report);
            auto close = new QDialogButtonBox(QDialogButtonBox::Close);
            close->button(QDialogButtonBox::Close)->setText("关闭");
            connect(close, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
            layout->addWidget(close);
            dialog.resize(820, 530);
            dialog.exec();
        });
    });
    uncertaintyBtn->setObjectName("uncertainty");
    note = new QLabel;
    root->addWidget(note);
    for (auto p : {bars, orbit, grid, radial})
        p->pick = [this](string s) { select(s); };
    connect(list, &QListWidget::currentItemChanged, this, [this](QListWidgetItem *i) {
        if (i) {
            selected = i->data(Qt::UserRole).toString().toStdString();
            draw(true);
        }
    });
    connect(sort, &QComboBox::currentIndexChanged, this, [this] { refresh(); });
    connect(model, &QComboBox::currentIndexChanged, this, [this] {
        advanced->setChecked(false);
        refresh();
    });
    connect(advanced, &QCheckBox::toggled, this, [this] { refresh(); });
    connect(threshold, &QDoubleSpinBox::valueChanged, this, [this] { refresh(); });
    connect(view, &QComboBox::currentIndexChanged, this, [this] { draw(); });
    for (auto s : {corner, gain, yaw, pitch, fov})
        connect(s, &QSpinBox::valueChanged, this, [this] { draw(); });
    for (auto s : {rows, cols})
        connect(s, &QSpinBox::valueChanged, this, [this] { invalidate(); });
    connect(step, &QDoubleSpinBox::valueChanged, this, [this] { invalidate(); });
    canvas->inspect = [this](QPointF pt) {
        auto f = frame();
        if (!f)
            return;
        P p(pt.x(), pt.y());
        double best = 20;
        for (int i = 0; i < int(f->uv.size()); i++)
            if (norm(p - f->uv[i]) < best) {
                best = norm(p - f->uv[i]);
                corner->setValue(i);
            }
        QString text = "u " + n(p.x, 1) + "   v " + n(p.y, 1);
        if (valid() && view->currentIndex() < 3) {
            auto k = current()->seed.k;
            V v;
            P t;
            if (k.ray(p, v) && k.project(v, t))
                text += "  [" + n(v[0]) + "," + n(v[1]) + "," + n(v[2]) + "]  " +
                        n(acos(v[2]) * 180 / CV_PI, 1) + "°   Δ " + n(norm(t - p), 7);
            else
                text += "   域外";
        }
        pixel->setText(text);
    };
    mainSplit->setSizes({234, 900, 300});
    center->setSizes({550, 215});
    upper->setSizes({580, 260});
    QSettings settings("CalibStudio", QCoreApplication::applicationName());
    for (auto s : {mainSplit, center, upper})
        s->restoreState(settings.value(s == mainSplit ? "main"
                                       : s == center  ? "center"
                                                      : "upper")
                            .toByteArray());
    refresh();
}

Workspace::~Workspace() {
    queue.shutdown();
    QSettings s("CalibStudio", QCoreApplication::applicationName());
    s.setValue("main", mainSplit->saveState());
    s.setValue("upper", upper->saveState());
    s.setValue("center", center->saveState());
}
void Workspace::guard(std::function<void()> f) {
    try {
        f();
    } catch (const std::exception &e) {
        note->setText(e.what());
        log->appendPlainText(e.what());
    }
}
string Workspace::id() {
    return models[model->currentIndex()];
}
Run *Workspace::current() {
    return set.runs.count(id()) ? &set.runs.at(id()) : nullptr;
}
Frame *Workspace::frame() {
    for (auto &f : request.frames)
        if (f.id == selected)
            return &f;
    return nullptr;
}
bool Workspace::valid() {
    return !dirty && current() && current()->ok();
}
double Workspace::rms(const Frame &f) const {
    auto i = set.runs.find(models[model->currentIndex()]);
    if (dirty || i == set.runs.end() || !i->second.ok())
        return -1;
    auto &d = i->second.doc.at(f.split);
    if (!d.contains("frames") || !d["frames"].contains(f.id))
        return -1;
    auto &x = d["frames"][f.id]["rms_px"];
    return x.is_number() ? x.get<double>() : -1;
}
void Workspace::updateBoard() {
    QSignalBlocker x(cols), y(rows), z(step);
    auto b = request.board;
    cols->setValue(b.cols);
    rows->setValue(b.rows);
    step->setValue(b.step * 1000);
    board->setText(
        QString("%1 × %2 方格  ·  %3 点  ·  原点 #0").arg(b.cols + 1).arg(b.rows + 1).arg(b.cols * b.rows));
    corner->setMaximum(b.cols * b.rows - 1);
}
void Workspace::invalidate() {
    request.board = {cols->value(), rows->value(), step->value() / 1000};
    refresh();
}
void Workspace::select(string s) {
    if (!list->count() || sort->currentIndex() > 1)
        sort->setCurrentIndex(0);
    for (int i = 0; i < list->count(); i++)
        if (list->item(i)->data(Qt::UserRole).toString() == q(s)) {
            list->setCurrentRow(i);
            return;
        }
}
void Workspace::worst() {
    double max = -1;
    string id;
    for (auto &f : request.frames)
        if (f.active() && f.split == "fit" && rms(f) > max) {
            max = rms(f);
            id = f.id;
        }
    if (!id.empty())
        select(id);
}
bool Workspace::freshHoldout() const {
    bool any = false;
    for (auto &f : request.frames)
        if (f.active() && f.split == "holdout") {
            any = true;
            if (reviewed.count(f.hash))
                return false;
        }
    return any;
}
void Workspace::refresh() {
    if (!set.finalModel.empty())
        for (auto &f : request.frames)
            if (f.active() && f.split == "holdout")
                reviewed.insert(f.hash);
    updateBoard();
    dirty = key(request) != set.fingerprint;
    auto a = current();
    bool ok = valid();
    bool have = !request.frames.empty();
    for (auto b : centralWidget()->findChildren<QPushButton *>())
        b->setEnabled(!busy);
    for (auto w : {static_cast<QWidget *>(mainSplit), static_cast<QWidget *>(cols)})
        w->setEnabled(!busy);
    undoBtn->setEnabled(!busy && !undo.empty());
    redoBtn->setEnabled(!busy && !redo.empty());
    auto channel = catalog.is_object() ? q(catalog.value("active_channel", "")) : QString();
    sequence->setText("图像序列    /    " + (channel.isEmpty() ? QString("—") : channel));
    saveA->setEnabled(ok && !busy);
    restoreA->setEnabled(!A.runs.empty() && !busy);
    saveA->setToolTip("请先取得当前模型的有效标定结果");
    restoreA->setToolTip("需已保存的对照 A");
    cancelBtn->setEnabled(busy);
    versions->setEnabled(!history.empty() && !busy);
    versions->setText(QString("版本 · %1").arg(history.size()));
    runBtn->setEnabled(have && !busy);
    allBtn->setEnabled(have && !busy && !advanced->isChecked());
    exportBtn->setEnabled(ok && !busy && !advanced->isChecked());
    finalBtn->setEnabled(ok && !busy && set.finalModel.empty() && freshHoldout() && !advanced->isChecked());
    finalBtn->setToolTip(!freshHoldout() ? "需新留出照片，已复核的图像不能再次评分"
                                         : "固定训练结果，首次打开留出集");
    exportBtn->setToolTip(ok ? "导出当前模型" : "请先标定当前输入");
    note->setText(busy                         ? "计算中…"
                  : !have                      ? "导入同一相机的棋盘照片或拖放文件夹"
                  : !set.runs.empty() && dirty ? "输入已变更 · 结果过期，请重标定"
                  : a && !a->ok()              ? q(a->doc.dump())
                  : ok ? q(a->doc["status"].get<string>() + "   /   " + set.id) + "   ·   请确认分组独立性"
                       : "请核对棋盘规格和分组，运行自动标定");
    QSignalBlocker lock(list);
    list->clear();
    vector<Frame *> seq;
    int active = 0, high = 0;
    double max = -1;
    auto cov = coverage(request);
    bars->values.clear();
    bars->ids.clear();
    bars->limit = threshold->value();
    orbit->ids.clear();
    orbit->boards.clear();
    orbit->projected.clear();
    orbit->spec = request.board;
    grid->grid = cov["cells"];
    radial->ids.clear();
    radial->values.clear();
    std::map<string, int> contribution;
    for (auto &g : grid->grid)
        if (g["frames"].size() == 1)
            contribution[g["frames"][0].get<string>()]++;
    for (auto &f : request.frames) {
        double e = rms(f);
        if (f.active() && f.split == "fit") {
            active++;
            if (e >= 0) {
                max = std::max(max, e);
                high += e > threshold->value();
                bars->values.push_back(e);
                bars->ids.push_back(f.id);
                if (a->eval["fit"].poses.count({f.id, -1})) {
                    orbit->ids.push_back(f.id);
                    orbit->boards.push_back(a->eval["fit"].poses.at({f.id, -1}));
                }
            }
        }
        int z = sort->currentIndex();
        if ((z == 2 && f.reason.empty()) || (z == 3 && e <= threshold->value()) || (z == 4 && f.enabled))
            continue;
        seq.push_back(&f);
    }
    if (sort->currentIndex() == 1)
        std::stable_sort(seq.begin(), seq.end(), [&](auto x, auto y) { return rms(*x) > rms(*y); });
    if (sort->currentIndex() == 5)
        std::stable_sort(seq.begin(), seq.end(),
                         [&](auto x, auto y) { return contribution[x->id] > contribution[y->id]; });
    for (auto f : seq) {
        auto hash = q(f->hash);
        if (!icons.contains(hash)) {
            auto mat = image(request.root / fs::u8path(f->path));
            if (!mat.empty())
                icons[hash] = QIcon(
                    QPixmap::fromImage(QImage(mat.data, mat.cols, mat.rows, mat.step, QImage::Format_BGR888)
                                           .scaled(64, 48, Qt::KeepAspectRatio, Qt::SmoothTransformation)));
        }
        auto e = rms(*f);
        auto item = new QListWidgetItem(
            icons[hash],
            q(fs::u8path(f->path).filename().u8string()) + "\n" +
                (!f->enabled          ? "停用"
                 : !f->reason.empty() ? "失败"
                                      : q(f->split) + " · " + QString::number(f->uv.size()) + " 点") +
                (e >= 0 ? "   " + n(e) : ""),
            list);
        item->setToolTip(q(f->path + " " + f->reason) + "  清晰度 " + n(f->sharp, 1));
        item->setData(Qt::UserRole, q(f->id));
        if (!f->active())
            item->setForeground(muted);
        else if (e > threshold->value())
            item->setForeground(gold);
        if (f->id == selected)
            list->setCurrentItem(item);
    }
    if (!list->currentItem() && list->count()) {
        list->setCurrentRow(0);
        selected = seq.front()->id;
    }
    QStringList stats = {
        "启用拟合图像\n" +
            (have ? QString::number(active) + " / " + QString::number(request.frames.size()) : QString("—")),
        "拟合 RMS\n" + (ok ? value(a->doc["fit"]["rms_px"]) + " px" : QString("—")),
        "最高帧误差\n" + (max >= 0 ? n(max) + " px" : QString("—")),
        "空间覆盖  ·  10 × 6\n" + (active ? n(100 * cov["fraction"].get<double>(), 1) + "%" : QString("—")),
        "超限图像\n" + (ok ? QString::number(high) : "—")};
    for (int i = 0; i < 5; i++)
        metrics[i]->setText(stats[i]);
    auto keys = names[model->currentIndex()];
    J uncertainty = ok ? a->doc.at("quality").value("uncertainty", J()) : J();
    bool estimated = uncertainty.is_object() && uncertainty.value("available", false);
    uncertaintyBtn->setEnabled(ok && !busy && !advanced->isChecked());
    uncertaintyBtn->setText(!ok         ? "内参不确定度"
                            : estimated ? "内参不确定度 · 标准差与相关性"
                                        : "内参不确定度 · 查看未估计原因");
    params->setRowCount(int(keys.size()));
    bool adv = advanced->isChecked();
    for (int i = 0; i < int(keys.size()); i++)
        for (int j = 0; j < 4; j++) {
            auto name = keys[i];
            QString text = j == 0   ? q(name)
                           : j == 3 ? ""
                           : !ok    ? "—"
                           : j == 1 ? value(a->log["initial"][name], 6)
                                    : value(a->doc["parameters"][name], 6);
            auto item = new QTableWidgetItem(text);
            item->setToolTip(text);
            if (j == 2 && estimated) {
                auto &sd = uncertainty.at("stddev");
                if (sd.contains(name))
                    item->setToolTip(text + "   σ ≈ " + QString::number(sd.at(name).get<double>(), 'g', 6) +
                                     (i < 4 ? " px" : ""));
                else
                    item->setToolTip(text + "   固定参数，未估计方差");
            }
            if (!(adv && j == 1))
                item->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable);
            if (j == 3) {
                if (adv)
                    item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
                auto locks = request.options.value("locks", vector<string>{});
                item->setCheckState(
                    std::find(locks.begin(), locks.end(), name) != locks.end() ? Qt::Checked : Qt::Unchecked);
            }
            if (j == 2)
                item->setForeground(teal);
            params->setItem(i, j, item);
        }
    for (auto p : {compare, quality, ab, solver})
        p->clear();
    if (dirty && !set.runs.empty())
        compare->appendPlainText("历史结果 · 输入已修改");
    compare->appendPlainText("模型    /    有效点 · 输入点    /    共同 RMS    /    外圈 P95    /    耗时");
    for (auto &[id, b] : set.runs) {
        auto d = b.doc;
        if (!b.ok()) {
            compare->appendPlainText(q(id + "  " + d["reason"].get<string>()));
            continue;
        }
        compare->appendPlainText(
            q(id) + "     " + value(d["select"]["points"], 0) + " / " + value(d["select"]["input"], 0) +
            "      " + value(d["common"]["rms_px"], 5) + " px      " + value(d["common"]["edge"]["p95"]) +
            "      " + value(d["elapsed_s"]) + " s" + (d["common"]["fair"] == true ? "" : "   无法公平比较"));
    }
    if (ok) {
        for (auto &x : a->doc["fit"]["radial"]) {
            radial->values.push_back(x["rms_px"].is_number() ? x["rms_px"].get<double>() : 0);
            radial->ids.push_back("");
        }
        for (auto &e : a->eval["fit"].points)
            if (e.valid)
                radial->ids[std::min(4, int(e.radius * 5))] = e.id;
        auto &d = a->doc;
        quality->appendPlainText(
            "最终复核  " + q(d["status"]) + "   留出 " + value(d["holdout"]["points"], 0) + " 点   RMS " +
            value(d["holdout"]["rms_px"]) + " px   外圈 P95 " + value(d["holdout"]["edge"]["p95"]) +
            "\n无设备级策略，不能证明实物精度 · 空格需补采\n" + q(d["quality"].dump(2)));
        solver->setPlainText(q(a->log["source"].dump() + "\n" + a->log["stages"].dump(2) + "\n" +
                               a->log["candidates"].dump(2)));
        if (A.runs.count(id()) && A.runs.at(id()).ok()) {
            auto old = A.runs.at(id()).doc;
            ab->appendPlainText(q(A.id + " → " + set.id) + "\n留出 RMS  " + value(old["holdout"]["rms_px"]) +
                                " → " + value(d["holdout"]["rms_px"]) + "\n" +
                                q(old["parameters"].dump() + "\n" + d["parameters"].dump() + "\n" +
                                  old["split"].dump() + "\n" + d["split"].dump()));
        }
    }
    draw(true);
    if (refreshed)
        refreshed();
}
static QPixmap pix(const cv::Mat &m) {
    return QPixmap::fromImage(QImage(m.data, m.cols, m.rows, m.step, QImage::Format_BGR888).copy());
}
void Workspace::showRegion() {
    auto b = request.measurement;
    canvas->region = QRect(b.x, b.y, b.width, b.height);
    canvas->viewport()->update();
    clearRegion->setEnabled(!busy && !b.empty());
    if (b.empty()) {
        regionLabel->setText("尚未选择测量区。支持原图、角点与投影、残差箭头视图。");
        return;
    }
    QString s = QString("<b style='color:#ffbf62'>原图 (%1, %2)　%3 × %4 px</b>　%5")
                    .arg(b.x)
                    .arg(b.y)
                    .arg(b.width)
                    .arg(b.height)
                    .arg(q(id()));
    if (!valid()) {
        regionLabel->setText(s + "　未验证，请先标定当前输入");
        return;
    }
    auto stats = regionStats(request, current()->eval);
    s += "<table cellspacing='0' cellpadding='2' width='100%'><tr style='color:#41dcc2'>"
         "<td>分组</td><td>帧</td><td>有效 / 输入</td><td>无效</td><td>中位数</td>"
         "<td>RMS</td><td>P95</td><td>最大 (px)</td></tr>";
    for (string split : {"fit", "select", "holdout"}) {
        s += QString("<tr><td>%1</td>").arg(split == "fit" ? "拟合" : split == "select" ? "选模" : "留出");
        if (!stats.contains(split)) {
            s += "<td colspan='7'>未打开</td></tr>";
            continue;
        }
        auto &x = stats.at(split);
        s += QString("<td>%1</td><td>%2 / %3</td><td>%4</td>")
                 .arg(x.at("frames").size())
                 .arg(value(x.at("points"), 0))
                 .arg(value(x.at("input"), 0))
                 .arg(value(x.at("invalid"), 0));
        if (x.at("rms_px").is_null())
            s += "<td colspan='4'>未验证</td>";
        else
            for (string k : {"median", "rms_px", "p95", "max"})
                s += "<td>" + value(x.at(k), 4) + "</td>";
        s += "</tr>";
    }
    regionLabel->setText(s + "</table>");
}
void Workspace::draw(bool fit) {
    canvas->canSelect = false;
    canvas->dragStart.reset();
    showRegion();
    for (auto p : {bars, orbit, grid, radial}) {
        p->selected = selected;
        p->update();
    }
    canvas->sc.clear();
    canvas->base = {};
    canvas->other = {};
    canvas->split = false;
    info->clear();
    heading->clear();
    canvas->viewport()->update();
    auto f = frame();
    if (!f) {
        heading->setText("拖放照片  /  导入文件夹");
        return;
    }
    auto source = request.root / fs::u8path(f->path);
    if (digest(bytes(source)) != f->hash) {
        dirty = true;
        exportBtn->setEnabled(false);
        finalBtn->setEnabled(false);
        note->setText("图像已被替换 · 请重新标定");
        showRegion();
        return;
    }
    auto im = image(source);
    if (im.empty())
        return;
    info->setText(QString("%1 × %2  ·  清晰度 %3\n").arg(f->w).arg(f->h).arg(n(f->sharp, 1)) +
                  q(f->method + " " + f->reason));
    heading->setText(q(f->path) + "   ·   " + q(f->split) + "   " +
                     (rms(*f) >= 0 ? n(rms(*f)) + " px" : "—"));
    canvas->sc.setSceneRect(0, 0, im.cols, im.rows);
    int mode = view->currentIndex();
    canvas->canSelect = mode < 3 && im.cols == request.w && im.rows == request.h;
    canvas->base = pix(im);
    auto map = [&](Run &b) {
        return pix(
            rectifyMap(b.seed.k, im.cols, im.rows, fov->value(), yaw->value(), pitch->value()).apply(im));
    };
    if (mode == 5 && (!A.runs.count(id()) || !A.runs.at(id()).ok() || reference.w != request.w ||
                      reference.h != request.h)) {
        heading->setText("请先保存同一模型、同分辨率的对照 A");
        mode = 0;
    }
    if (mode >= 3 && valid()) {
        auto b = map(*current());
        if (mode == 3)
            canvas->base = b;
        else {
            canvas->other = b;
            canvas->split = true;
            if (mode == 5 && A.runs.count(id()) && A.runs.at(id()).ok())
                canvas->base = map(A.runs.at(id()));
        }
    }
    if ((mode == 1 || mode == 2) && !needsDetection(request)) {
        QPainter p(&canvas->base);
        p.setRenderHint(QPainter::Antialiasing);
        p.setBrush(Qt::NoBrush);
        for (int i = 0; i < int(f->uv.size()); i++) {
            auto u = f->uv[i];
            p.setPen(QPen(f->excluded.count(i) ? muted : teal, 2));
            p.drawEllipse(QPointF(u.x, u.y), 4, 4);
            if (i == corner->value()) {
                p.setPen(QPen(gold, 3));
                p.drawEllipse(QPointF(u.x, u.y), 10, 10);
                p.drawText(QPointF(u.x + 10, u.y - 10), QString::number(i));
            }
        }
        if (valid() && current()->eval.count(f->split))
            for (auto &e : current()->eval.at(f->split).points)
                if (e.id == selected && e.valid) {
                    auto u = e.obs, d = e.pred - u;
                    p.setPen(QPen(blue, 3));
                    p.drawPoint(QPointF(e.pred.x, e.pred.y));
                    if (mode == 2) {
                        QLineF line(u.x, u.y, u.x + gain->value() * d.x, u.y + gain->value() * d.y);
                        p.setPen(QPen(gold, 2));
                        p.drawLine(line);
                        if (line.length() > 4)
                            for (int a : {-25, 25}) {
                                QLineF tip(line.p2(), line.p1());
                                tip.setLength(4);
                                tip.setAngle(tip.angle() + a);
                                p.drawLine(tip);
                            }
                    }
                    if (e.corner == corner->value())
                        heading->setText(heading->text() + "   #" + QString::number(e.corner) + "  Δ " +
                                         n(norm(d)) + " px");
                }
    }
    if (fit)
        canvas->fit();
    canvas->viewport()->update();
}
void Workspace::work(std::function<void(Request &, RunSet &, Job &)> operation, Action action) {
    if (busy && action == Action::Other)
        return;
    auto progress = [this](studio::JobId id, const string &stage) {
        QMetaObject::invokeMethod(
            this,
            [this, id, stage] {
                if (!busy || ticket.id != id)
                    return;
                note->setText(q(stage));
                log->appendPlainText(q(stage));
            },
            Qt::QueuedConnection);
    };
    auto finish = [this, action](studio::JobId id, const studio::Outcome &out) {
        QMetaObject::invokeMethod(
            this,
            [this, id, out, action] {
                if (ticket.id != id)
                    return;
                busy = false;
                ticket = {};
                if (out.state == studio::Phase::Succeeded) {
                    request = out.snapshot->input;
                    set = out.snapshot->results;
                    if (action == Action::Import) {
                        catalog = nullptr;
                        projectFile.clear();
                        history.clear();
                        reference = {};
                        A = {};
                        undo.clear();
                        redo.clear();
                        icons.clear();
                    }
                    if (action == Action::Solve &&
                        std::any_of(set.runs.begin(), set.runs.end(),
                                    [](const auto &entry) { return entry.second.ok(); }))
                        history.push_back({request, set});
                }
                refresh();
                if (out.state == studio::Phase::Cancelled)
                    note->setText("已取消 · 保留前次结果");
                if (out.state == studio::Phase::Failed) {
                    note->setText(q(out.error.at("reason").get<string>()));
                    log->appendPlainText(q(out.error.dump()));
                }
            },
            Qt::QueuedConnection);
    };
    if (busy)
        ticket.cancel();
    auto checked = [operation = std::move(operation), action](Request &r, RunSet &s, Job &job) {
        operation(r, s, job);
        if (action != Action::Solve)
            return;
        string failure = "标定失败，保留前次结果";
        for (auto &[id, candidate] : s.runs) {
            if (candidate.ok())
                return;
            failure += " · " + id + " " + candidate.doc.value("reason", "unknown error");
        }
        throw std::runtime_error(failure);
    };
    ticket = queue.submit({request, set}, std::move(checked), progress, finish);
    busy = true;
    refresh();
}
void Workspace::import(fs::path root, vector<fs::path> files) {
    work(
        [root, files](Request &r, RunSet &s, Job &j) {
            r.root = root;
            r.measurement = {};
            r.options = J::object();
            detect(r, j, files);
            s = {};
        },
        Action::Import);
}
void Workspace::rerunProject() {
    if (projectFile.empty() || busy || dirty || advanced->isChecked() || !set.finalModel.empty())
        throw std::invalid_argument("请先打开未修改、未最终复核的 V2 工程，并关闭辅助模式。");
    auto target = id();
    work(
        [file = projectFile, target](Request &r, RunSet &s, Job &job) {
            auto frozen = studio::loadProjectInput(file, job);
            if (key(frozen) != key(r))
                throw std::runtime_error("工程输入已改变，请重新打开。");
            if (frozen.options.contains("initial") ||
                !frozen.options.value("locks", vector<string>{}).empty())
                throw std::invalid_argument("请打开自动模式工程。");
            r = std::move(frozen);
            s = studio::solveMono(r, {target}, "", job);
            studio::publishRun(file, r, s, studio::capabilities(), job);
        },
        Action::Solve);
}
void Workspace::start(bool all, bool final) {
    if (final && !freshHoldout()) {
        note->setText("没有未使用的留出集");
        return;
    }
    if (!final && !set.finalModel.empty()) {
        note->setText("留出集已使用。请重新导入并划分新的独立采集组。");
        return;
    }
    auto currentId = id();
    bool adv = advanced->isChecked();
    J opts = J::object();
    if (adv) {
        vector<string> locks;
        J init;
        int m = model->currentIndex();
        for (int i = 0; i < params->rowCount(); i++) {
            auto name = names[m][i];
            bool ok;
            auto x = params->item(i, 1)->text().toDouble(&ok);
            if (!ok)
                throw std::invalid_argument("请输入全部初值");
            init[name] = x;
            if (params->item(i, 3)->checkState() == Qt::Checked)
                locks.push_back(name);
        }
        camera(currentId, init);
        opts["initial"] = init;
        opts["locks"] = locks;
    }
    bool recheck = needsDetection(request);
    work(
        [=](Request &r, RunSet &s, Job &j) {
            if (final) {
                validateFinal(s, r, currentId, j);
                return;
            }
            r.options = opts;
            bool changed = recheck;
            for (auto &f : r.frames) {
                auto file = r.root / fs::u8path(f.path);
                j.check();
                if (f.reason == "source changed" || digest(bytes(file)) != f.hash)
                    changed = true;
            }
            if (changed)
                redetect(r, j);
            s = studio::solveMono(r, all ? models : vector<string>{currentId}, "", j);
        },
        Action::Solve);
}
void Workspace::edit(int action) {
    auto r = request;
    auto ids = list->selectedItems();
    for (auto &f : r.frames) {
        if (action == 1 && f.split == "fit") {
            f.enabled = true;
            f.excluded.clear();
        }
        if (f.split != "fit")
            continue;
        if (action == 0)
            for (auto item : ids)
                if (item->data(Qt::UserRole).toString() == q(f.id))
                    f.enabled = !f.enabled;
        if (action == 3 && valid()) {
            for (auto &mark : current()->doc.at("quality").at("outliers").at("points"))
                if (mark.at("frame_id") == f.id)
                    f.excluded.insert(mark.at("corner_id").get<int>());
        }
        if (action == 2 && selected == f.id && !f.excluded.erase(corner->value()))
            f.excluded.insert(corner->value());
    }
    if (valid()) {
        vector<double> errors;
        for (auto &f : r.frames)
            if (f.active())
                for (auto &e : current()->eval["fit"].points)
                    if (e.id == f.id && !f.excluded.count(e.corner))
                        errors.push_back(norm(e.pred - e.obs));
        if (QMessageBox::question(this, "预览调整",
                                  "按旧参数统计 RMS " + value(stats(errors)["rms_px"]) + " px\n覆盖 " +
                                      value(coverage(request)["fraction"]) + " → " +
                                      value(coverage(r)["fraction"]) + "\n修改后请重新求解。继续？") !=
            QMessageBox::Yes)
            return;
    }
    try {
        checkGrouping(r);
    } catch (const std::exception &e) {
        note->setText(q(e.what()));
        return;
    }
    redo.clear();
    undo.push_back(request);
    request = r;
    refresh();
}
void Workspace::showVersions() {
    QDialog dialog(this);
    dialog.setWindowTitle("工程版本");
    auto layout = new QVBoxLayout(&dialog);
    layout->addWidget(new QLabel("每次成功标定与最终复核各保存一个版本。恢复版本不会重置留出集使用记录。"));
    auto table = new QTableWidget(0, 8);
    table->setObjectName("versionTable");
    table->setHorizontalHeaderLabels(
        {"版本", "模型", "状态", "拟合帧", "拟合 RMS", "选模 RMS", "留出 RMS", "运行 ID"});
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setSelectionMode(QAbstractItemView::SingleSelection);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->verticalHeader()->hide();
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    vector<std::pair<size_t, string>> rows;
    int preferred = -1;
    for (size_t i = history.size(); i > 0; --i) {
        auto &v = history[i - 1];
        for (auto &[name, run] : v.results.runs) {
            if (!run.ok())
                continue;
            auto &d = run.doc;
            int row = table->rowCount();
            bool fresh = key(v.input) == v.results.fingerprint;
            QStringList values = {QString::number(i),
                                  q(name),
                                  fresh ? q(d.at("status")) : "已过期",
                                  QString::number(d.at("split").at("fit").size()),
                                  value(d.at("fit").at("rms_px"), 5),
                                  value(d.at("select").at("rms_px"), 5),
                                  value(d.at("holdout").at("rms_px"), 5),
                                  q(v.results.id)};
            table->insertRow(row);
            rows.emplace_back(i - 1, name);
            for (int c = 0; c < values.size(); c++) {
                auto item = new QTableWidgetItem(values[c]);
                if (!fresh)
                    item->setFlags(Qt::NoItemFlags);
                else if (c == 0 || c == 1)
                    item->setForeground(teal);
                table->setItem(row, c, item);
            }
            if (fresh && preferred < 0 && name == id())
                preferred = row;
        }
    }
    layout->addWidget(table);
    auto buttons = row(layout);
    auto hint = new QLabel("误差单位 px　·　— 表示无评分");
    buttons->addWidget(hint, 1);
    auto apply = [&](bool pin) {
        if (table->selectedItems().empty())
            return;
        const auto &[index, name] = rows.at(table->currentRow());
        const auto &version = history.at(index);
        try {
            Job check;
            checkFiles(version.input, check);
            if (key(version.input) != version.results.fingerprint)
                throw std::runtime_error("历史输入已变化，不能恢复");
        } catch (const std::exception &e) {
            hint->setText(q(e.what()));
            return;
        }
        if (pin) {
            reference = version.input;
            A = version.results;
        } else {
            request = version.input;
            set = version.results;
            undo.clear();
            redo.clear();
        }
        {
            QSignalBlocker blockModel(model), blockEdit(advanced);
            advanced->setChecked(false);
            model->setCurrentIndex(int(std::find(models.begin(), models.end(), name) - models.begin()));
        }
        dialog.accept();
        refresh();
    };
    auto pin = button(buttons, "设为对照 A", [&] { apply(true); });
    auto restoreBtn = button(buttons, "恢复版本", [&] { apply(false); });
    restoreBtn->setObjectName("restoreVersion");
    button(buttons, "关闭", [&] { dialog.reject(); });
    auto enable = [&] {
        pin->setEnabled(!table->selectedItems().empty());
        restoreBtn->setEnabled(pin->isEnabled());
    };
    connect(table, &QTableWidget::itemSelectionChanged, &dialog, enable);
    if (preferred >= 0)
        table->selectRow(preferred);
    enable();
    dialog.resize(890, 400);
    dialog.exec();
}
void Workspace::save(fs::path file) {
    if (fs::exists(file))
        throw std::runtime_error("请另存为新文件");
    auto base = fs::absolute(file).parent_path();
    auto j = projectData(request, set, base);
    if (!catalog.empty())
        j["catalog"] = studio::relocateCatalog(catalog, {}, base);
    j["reviewed"] = reviewed;
    j["history"] = J::array();
    for (auto &version : history)
        j["history"].push_back(projectData(version.input, version.results, base));
    if (!A.runs.empty())
        j["A"] = projectData(reference, A, base);
    QSaveFile out(q(file.u8string()));
    auto s = j.dump();
    if (!out.open(QIODevice::WriteOnly) || out.write(s.data(), s.size()) != qint64(s.size()) || !out.commit())
        throw std::runtime_error("保存失败");
}
void Workspace::replaceInput(Request input, J sources) {
    if (busy)
        return;
    projectFile.clear();
    catalog = std::move(sources);
    request = std::move(input);
    set = {};
    set.fingerprint = key(request);
    A = {};
    reference = {};
    history.clear();
    undo.clear();
    redo.clear();
    preview.reset();
    icons.clear();
    selected.clear();
    QSignalBlocker a(advanced), s(sort), v(view);
    advanced->setChecked(false);
    sort->setCurrentIndex(0);
    view->setCurrentIndex(0);
    refresh();
}
void Workspace::open(fs::path file) {
    auto j = studio::readMono(file);
    J recovery;
    bool v2 = J::parse(bytes(file)).contains("schema_version");
    if (v2 && fs::exists(file.parent_path() / "runs"))
        recovery = studio::recoverRuns(file);
    auto base = fs::absolute(file).parent_path();
    Request r, ref;
    RunSet s, a;
    restore(j, r, s, base);
    if (j.contains("A"))
        restore(j.at("A"), ref, a, base);
    vector<Version> loaded;
    auto used = reviewed;
    for (auto hash : j.value("reviewed", vector<string>{}))
        used.insert(hash);
    if (j.contains("history")) {
        if (!j.at("history").is_array())
            throw std::invalid_argument("invalid version list");
        for (auto &entry : j.at("history")) {
            auto &v = loaded.emplace_back();
            restore(entry, v.input, v.results, base);
            if (!v.results.finalModel.empty())
                for (auto &f : v.input.frames)
                    if (f.split == "holdout" && f.enabled)
                        used.insert(f.hash);
        }
    }
    auto restoredCatalog = studio::relocateCatalog(j.value("catalog", J()), base, {});
    ticket.cancel();
    ticket = {};
    busy = false;
    catalog = std::move(restoredCatalog);
    icons.clear();
    selected.clear();
    preview.reset();
    projectFile = v2 ? fs::absolute(file) : fs::path{};
    history = std::move(loaded);
    reviewed = std::move(used);
    request = r;
    set = s;
    A = a;
    reference = ref;
    undo.clear();
    redo.clear();
    refresh();
    if (!recovery.is_null()) {
        auto message = QString("工程运行记录 · 可用 %1 · 恢复 %2 · 异常 %3 · 未完成 %4 · 求解失败 %5")
                           .arg(int(recovery["available"].size()))
                           .arg(int(recovery["recovered"].size()))
                           .arg(int(recovery["invalid"].size()))
                           .arg(int(recovery["incomplete"].size()))
                           .arg(int(recovery["failed"].size()));
        note->setText(message);
        log->appendPlainText(message + "\n" + q(recovery.dump(2)));
    }
}
void Workspace::exportDialog() {
    if (!valid())
        return;
    QMessageBox box(QMessageBox::Information, "导出标定结果",
                    q(id()) + "   /   " + q(current()->doc["status"].get<string>()) +
                        "\n\nresult.json   ·   result.yaml   ·   report.html\nframes.csv   ·   corners.csv   "
                        "·   poses.csv\nquality.json   ·   solver.json\n\n包含检测记录、分组和模型比较",
                    QMessageBox::Ok | QMessageBox::Cancel, this);
    auto includeImages = new QCheckBox("附带校正图和有效掩膜");
    box.setCheckBox(includeImages);
    if (box.exec() != QMessageBox::Ok)
        return;
    auto dir = QFileDialog::getExistingDirectory(this);
    if (dir.isEmpty())
        return;
    auto target = id();
    auto out = pathOf(dir) / (set.id + "-" + target);
    work([out, target, images = includeImages->isChecked(), hfov = fov->value(), horizontal = yaw->value(),
          vertical = pitch->value()](Request &r, RunSet &s, Job &j) {
        RunSet one = s;
        one.runs.clear();
        one.runs[target] = s.runs.at(target);
        publish(one, r, out, j, images, hfov, horizontal, vertical);
    });
}
void Workspace::dragEnterEvent(QDragEnterEvent *e) {
    if (!busy && e->mimeData()->hasUrls())
        e->acceptProposedAction();
}
void Workspace::dropEvent(QDropEvent *e) {
    vector<fs::path> paths;
    for (auto url : e->mimeData()->urls())
        if (url.isLocalFile())
            paths.push_back(pathOf(url.toLocalFile()));
    if (paths.empty())
        return;
    auto first = paths.front();
    if (fs::is_directory(first))
        import(first, {});
    else
        import(first.parent_path(), paths);
}

J Workspace::manualCamera() {
    if (!advanced->isChecked() || request.w <= 0 || request.h <= 0)
        throw std::invalid_argument("先导入照片，勾选辅助模式，填写初始列");
    J init;
    int m = model->currentIndex();
    for (int i = 0; i < params->rowCount(); i++) {
        bool ok;
        double x = params->item(i, 1)->text().toDouble(&ok);
        if (!ok || !std::isfinite(x))
            throw std::invalid_argument("参数必须为有限数值");
        init[names[m][i]] = x;
    }
    camera(id(), init);
    return {{"schema_version", 1},    {"source", "manual"},
            {"model", id()},          {"init_mode", "assisted"},
            {"status", "unverified"}, {"solver_usable", false},
            {"converged", false},     {"image_size", {request.w, request.h}},
            {"parameters", init}};
}
void Workspace::manualPreview() {
    auto d = manualCamera();
    auto f = frame();
    if (!f)
        throw std::invalid_argument("请选择照片");
    auto im = image(request.root / fs::u8path(f->path));
    auto map = rectifyMap(loadCamera(d), request.w, request.h, fov->value(), yaw->value(), pitch->value());
    auto pic = pix(map.apply(im));
    QDialog dlg(this);
    dlg.setWindowTitle("手填校正预览 · 未验证");
    auto l = new QVBoxLayout(&dlg);
    auto label = new QLabel;
    label->setPixmap(pic.scaled(850, 520, Qt::KeepAspectRatio, Qt::SmoothTransformation));
    l->addWidget(label);
    l->addWidget(new QLabel("仅保存手填设置，不影响自动结果。有效像素 " +
                            n(100. * cv::countNonZero(map.mask) / map.mask.total(), 1) + "%"));
    button(l, "另存为 manual JSON", [&] {
        auto p = QFileDialog::getSaveFileName(&dlg, "另存为", "manual.json");
        if (p.isEmpty())
            return;
        QFile out(p);
        auto s = d.dump(2);
        if (!out.open(QIODevice::NewOnly | QIODevice::WriteOnly) ||
            out.write(s.data(), s.size()) != qint64(s.size())) {
            QMessageBox::warning(&dlg, "保存失败", "请选择可写的新路径");
            return;
        }
        dlg.accept();
    });
    dlg.exec();
}
void Workspace::checks() {
    if (!valid()) {
        note->setText("请先完成当前参数的标定");
        tabs->setCurrentIndex(5);
        return;
    }
    auto d = current()->doc;
    auto info = d["quality"];
    QDialog dialog(this);
    dialog.setWindowTitle("可信度检查 · " + q(id()));
    auto layout = new QVBoxLayout(&dialog);
    auto heading = new QLabel("候选结果  /  " + q(d["status"].get<string>()) + "     未提供设备级验收策略");
    heading->setObjectName("title");
    layout->addWidget(heading);
    auto entry = [&](QString name, QString status, QString measurement, QString jump,
                     std::function<void()> go) {
        auto line = row(layout);
        auto key = new QLabel(name);
        key->setMinimumWidth(102);
        line->addWidget(key);
        auto flag = new QLabel(status);
        flag->setMinimumWidth(68);
        flag->setStyleSheet(status == "通过" ? "color:#41dcc2" : "color:#ffbf62");
        line->addWidget(flag);
        line->addWidget(new QLabel(measurement), 1);
        button(line, jump, [&dialog, go] {
            dialog.accept();
            go();
        });
    };
    auto rank = info["rank"];
    entry("求解与局部秩", rank.empty() ? "未验证" : "通过",
          "已收敛  ·  局部内参秩 " + value(rank["intrinsic_rank"], 0) + " / " + value(rank["free"], 0),
          "求解过程", [this] { tabs->setCurrentIndex(1); });
    auto fraction = info["coverage"]["fraction"].get<double>();
    entry("空间覆盖", fraction < 1 ? "待复核" : "通过",
          n(fraction * 100, 1) + "%  ·  目标区空格需补拍，外圈扇区 " +
              QString::number(info["coverage"]["edge_sectors_of_8"].size()) + " / 8",
          "覆盖热图", [this] {
              aux->show();
              aux->setCurrentIndex(0);
          });
    auto range = [](J vals) {
        auto mm = std::minmax_element(vals.begin(), vals.end());
        return vals.empty() ? QString("—") : value(*mm.first, 2) + "–" + value(*mm.second, 2);
    };
    entry("尺度与姿态", "待复核",
          "面积占比 " + range(info["area_fraction"]) + "  ·  倾角 " + range(info["tilts_deg"]) + "°",
          "查看姿态", [this] {
              aux->show();
              aux->setCurrentIndex(1);
          });
    entry("投影有效域", d["fit"]["invalid"] == 0 ? "通过" : "不通过",
          "拟合无效 " + value(d["fit"]["invalid"], 0) + " / " + value(d["fit"]["input"], 0) +
              "   最大实测入射角 " + value(d["fit"]["max_angle_deg"], 1) + "°",
          "径向分布", [this] {
              aux->show();
              aux->setCurrentIndex(2);
          });
    entry("参数边界", info["bounds_hit"].empty() ? "通过" : "待复核",
          "触及求解边界 " + q(info["bounds_hit"].dump()), "查看参数", [this] { tabs->setCurrentIndex(1); });
    auto repeat = info["leave_group_out"];
    double worst = 0;
    int count = 0;
    if (repeat.is_array())
        for (auto &v : repeat)
            if (v["ray_deg_p95"].is_number()) {
                count++;
                worst = std::max(worst, v["ray_deg_p95"].get<double>());
            }
    entry("留组重算", count ? "待复核" : "未验证",
          count ? QString("%1 次 · 最大射线夹角 P95  %2°").arg(count).arg(n(worst, 4))
                : "缺少足够的独立组或重算未收敛",
          "重算明细", [this] { tabs->setCurrentIndex(4); });
    auto h = d["holdout"];
    entry("独立复核", h["points"] > 0 ? "待复核" : "未验证",
          "留出 " + value(h["points"], 0) + " 点  ·  RMS " + value(h["rms_px"]) + " px  ·  外圈 P95 " +
              value(h["edge"]["p95"]) + " px",
          "验证详情", [this] { tabs->setCurrentIndex(4); });
    auto suggestions = info["outliers"]["points"];
    entry("异常角点", suggestions.empty() ? "通过" : "待复核",
          "MAD 提示阈值 " + value(info["outliers"]["threshold_px"]) + " px  ·  " +
              QString::number(suggestions.size()) + " 个拟合点",
          "查看异常", [this, suggestions] {
              if (suggestions.empty()) {
                  this->worst();
                  return;
              }
              auto p = suggestions.front();
              select(p.at("frame_id"));
              corner->setValue(p.at("corner_id"));
              view->setCurrentIndex(2);
          });
    if (!suggestions.empty() && set.finalModel.empty())
        button(layout, "预览批量停用建议点 · 确认后须重算", [this, &dialog] {
            dialog.accept();
            edit(3);
        });
    dialog.resize(650, dialog.sizeHint().height());
    dialog.exec();
}
