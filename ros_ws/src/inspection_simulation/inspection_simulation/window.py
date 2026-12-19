"""Inspector console shared by live ROS and the recorded evaluation."""

from math import cos, sin
import os

import numpy as np
from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W

from .navigation import LONG, PERIOD, RING
from .vision import measure

INK = '#162e40'
TEAL = '#007c74'
GOLD = '#ee9022'
RED = '#bc3546'
BLUE = '#365be2'


def image(data):
    h, w, _ = data.shape
    return G.QImage(data.data, w, h, 3*w, G.QImage.Format_RGB888).copy()


def mark(p, point, color, size=5):
    p.setPen(G.QPen(G.QColor('white'), 1.4))
    p.setBrush(G.QColor(color))
    p.drawEllipse(C.QPointF(*point), size, size)
    p.setBrush(C.Qt.NoBrush)


class Maps(W.QWidget):
    """Orthographic cloud and clickable cylindrical coordinates."""

    def __init__(self, ui):
        super().__init__()
        self.ui = ui
        self.angle = .45
        self.start = None
        self.cache = None
        self.setMinimumSize(460, 410)
        self.setToolTip('Drag the 3D view to rotate. Click the lower map to drive.')

    def mousePressEvent(self, event):
        if event.y() < self.height()*.53:
            self.start = event.x()
        else:
            for record in self.ui.node.survey.records:
                px, py = self.point(record['x'], record['u'])
                if (record['status'] in ('accepted', 'corrected', 'added')
                        and (px-event.x())**2 + (py-event.y())**2 < 64):
                    self.ui.selected = record
                    self.ui.revisit()
                    return
            x, u = self.inverse(event.x(), event.y())
            if 0 <= x <= 6 and abs(u) <= PERIOD/2:
                self.ui.node.go('Point', (x, u))

    def mouseMoveEvent(self, event):
        if self.start is not None:
            self.angle += (event.x()-self.start)*.01
            self.start = event.x()
            self.update()

    def mouseReleaseEvent(self, event):
        self.start = None

    def inverse(self, x, y):
        return (x-65)*6/(self.width()-90), (.765*self.height()-y)*PERIOD/(.35*self.height())

    def point(self, x, u):
        y = .765 - .35*((u/PERIOD+.5) % 1-.5)
        return 65+x/6*(self.width()-90), y*self.height()

    def paintEvent(self, event):
        p = G.QPainter(self)
        w, h = self.width(), self.height()
        n = self.ui.node
        e, survey, d = n.e, n.survey, n.driver
        p.fillRect(self.rect(), G.QColor('white'))
        p.setPen(G.QColor(INK))
        p.drawText(16, 24, '3D scan   /   Drag to rotate')
        p.drawText(16, int(.54*h), 'Wall map   /   Click a destination')
        p.drawText(w-188, int(.54*h), f'{survey.covered.mean():.2%} of wall viewed')
        scale = min((w-50)/7, (.46*h-16)/3.9)
        a = self.angle

        def project(x, y, z):
            return (w/2 + scale*((x-3)*cos(a)-y*sin(a)),
                    h*.275 + scale*(.3*((x-3)*sin(a)+y*cos(a))-.95*z))

        def surface(x, u):
            return project(x, 1.2*sin(u/1.2), -1.2*cos(u/1.2))

        if e.cloud:
            key = (id(e), int(e.last_map))
            if self.cache != key:
                self.cache = key
                self.points = e.points()[::max(1, len(e.cloud)//18000)]
            xx, yy = project(*self.points.T)
            rgb = np.full((int(.46*h), w, 3), 255, np.uint8)
            row = np.clip((yy-32).astype(int), 0, len(rgb)-1)
            col = np.clip(xx.astype(int), 0, w-1)
            rgb[row, col] = [140, 171, 190]
            p.drawImage(0, 32, image(rgb))
        p.setRenderHint(G.QPainter.Antialiasing)
        for x in (0, 6):
            p.setPen(G.QPen(G.QColor('#9ab1c0'), 1))
            p.drawPolyline(G.QPolygonF([C.QPointF(*surface(x, t))
                                        for t in np.linspace(0, PERIOD, 100)]))
        left, top, width, height = 65, .59*h, w-90, .35*h
        p.fillRect(C.QRectF(left, top, width, height), G.QColor('#ecf2f6'))
        for label, frac in [('Top', .005), ('Left', .25), ('Floor', .5),
                            ('Right', .75), ('Top', 1.)]:
            y = int(top+frac*height)
            p.setPen(G.QColor(INK))
            p.drawText(9, y+4, label)
            p.setPen(G.QColor('#c5d5df'))
            p.drawLine(left, y, w-25, y)
        for i in range(7):
            x = int(left+i*width/6)
            p.setPen(G.QColor('#d2dfe6'))
            p.drawLine(x, int(top), x, int(top+height))
            p.setPen(G.QColor(INK))
            p.drawText(x-9, int(top+height)+21, f'{i} m')
        p.setPen(G.QPen(G.QColor('#8599aa'), 1.5, C.Qt.DashLine))
        p.drawLine(C.QPointF(*self.point(0, 0)), C.QPointF(*self.point(6, 0)))
        x = self.point(3.6, 0)[0]
        p.drawLine(C.QPointF(x, top), C.QPointF(x, top+height))
        for radius, color in [(.65, '#f4d2d7'), (.30, RED)]:
            p.setPen(C.Qt.NoPen)
            p.setBrush(G.QColor(color))
            p.drawEllipse(C.QPointF(*self.point(2, PERIOD/4)),
                          width*radius/6, height*radius/PERIOD)
        p.setBrush(C.Qt.NoBrush)
        if e.trace:
            p.setPen(G.QPen(G.QColor('#63cdbc'), 5))
            for x, u in e.trace:
                p.drawPoint(C.QPointF(*self.point(x+.21, u)))
                p.drawPoint(C.QPointF(*surface(x+.21, u)))
            p.setPen(G.QPen(G.QColor(INK), 2))
            for x, u in e.trace:
                p.drawPoint(C.QPointF(*self.point(x, u)))
                p.drawPoint(C.QPointF(*surface(x, u)))
        if d.mode:
            p.setPen(G.QPen(G.QColor(BLUE), 3))
            for pt in d.path:
                p.drawPoint(C.QPointF(*self.point(*pt)))
            mark(p, self.point(*d.goal), BLUE, 6)
        for item in survey.records:
            if item['status'] != 'rejected':
                col = RED if item['status'] == 'pending' else TEAL
                for view in (self.point, surface):
                    mark(p, view(item['x'], item['u']), col)
        if e.ready:
            for view in (self.point, surface):
                mark(p, view(*e.pos), GOLD, 8)
        p.end()


class CameraView(W.QLabel):

    def __init__(self, ui):
        super().__init__('Waiting for RGB-D')
        self.ui = ui
        self.setFixedSize(320, 240)
        self.setAlignment(C.Qt.AlignCenter)

    def mousePressEvent(self, event):
        if self.ui.editing:
            self.ui.line.append((event.x(), event.y()))
            self.ui.refresh()


class Console(W.QWidget):

    def __init__(self, node):
        super().__init__()
        self.node = node
        self.frozen = self.selected = None
        self.editing = False
        self.line = []
        self.setWindowTitle('Vessel inspection')
        self.resize(1160, 780)
        self.setStyleSheet("""
          QWidget { background:#edf2f5; color:#162e40; font: 14px 'DejaVu Sans'; }
          QPushButton { background:white; border:1px solid #cedae2; border-radius:5px;
                        padding:8px 10px; font-weight:600; }
          QPushButton:hover { background:#d3eeeb; }
          QPushButton:disabled { color:#81929a; }
          QListWidget { background:white; border:0; padding:5px; }
          QListWidget::item { padding:5px; }
          QListWidget::item:selected { background:#d5eee8; color:#163443; }
        """)
        root = W.QVBoxLayout(self)
        root.setContentsMargins(18, 16, 18, 14)
        header = W.QHBoxLayout()
        root.addLayout(header)
        title = W.QLabel('Vessel inspection')
        title.setStyleSheet('font-size:22px;font-weight:bold')
        header.addWidget(title)
        self.state = W.QLabel()
        header.addWidget(self.state, 1, C.Qt.AlignRight | C.Qt.AlignVCenter)
        body = W.QHBoxLayout()
        root.addLayout(body, 1)
        main, side = W.QVBoxLayout(), W.QVBoxLayout()
        body.addLayout(main, 1)
        body.addSpacing(10)
        body.addLayout(side)
        self.maps = Maps(self)
        main.addWidget(self.maps, 1)
        legend = W.QLabel()
        legend.setText('&nbsp; &nbsp; '.join(f'<b style="color:{c}">{t}</b>' for c, t in [
            ('#a35800', '● Robot'), (INK, '━ Driven'), (TEAL, '▰ Viewed'),
            (RED, '● Pending'), (TEAL, '● Confirmed'), (BLUE, '● Goal')]))
        main.addWidget(legend)
        self.note = W.QLabel('Select a weld or click the wall map. Red disk = manhole.')
        main.addWidget(self.note)

        def row(box, actions):
            layout = W.QHBoxLayout()
            box.addLayout(layout)
            buttons = []
            for label, slot in actions:
                btn = W.QPushButton(label)
                btn.clicked.connect(lambda checked=False, fn=slot: fn())
                layout.addWidget(btn)
                buttons.append(btn)
            return buttons

        buttons = row(main, [('Follow length', lambda: node.go(LONG)),
                             ('Follow ring', lambda: node.go(RING)), ('Stop', node.stop)])
        buttons[-1].setStyleSheet('background:#b42b40;color:white')
        self.caption = W.QLabel()
        side.addWidget(self.caption)
        self.camera = CameraView(self)
        side.addWidget(self.camera, 0, C.Qt.AlignCenter)
        self.list = W.QListWidget()
        self.list.setMaximumWidth(340)
        self.list.itemClicked.connect(self.pick)
        self.list.itemActivated.connect(self.pick)
        side.addWidget(self.list, 1)
        self.review_buttons = row(side, [('Accept', lambda: self.decide('accepted')),
                                         ('Reject', lambda: self.decide('rejected')),
                                         ('Revisit', self.revisit)])
        self.edit_buttons = row(side, [('Correct', lambda: self.edit(False)),
                                       ('Add', lambda: self.edit(True)), ('Live', self.live)])
        self.save_button, self.export_button = row(side, [('Save trace', self.commit),
                                                          ('Export CSV', self.export)])
        self.refresh()

    def live(self):
        self.selected = self.frozen = None
        self.editing = False
        self.line = []
        self.list.clearSelection()
        driver = getattr(self.node, 'driver', None)
        if getattr(driver, 'status', None) == 'Paused for tracing':
            driver.status = 'Ready'
        self.note.setText('Live camera')
        self.refresh()

    def pick(self, entry):
        self.selected = self.node.survey.records[self.list.row(entry)]
        self.list.setCurrentItem(entry)
        self.frozen = self.node.survey.get_frame(self.selected)
        self.editing = False
        self.note.setText('Saved image. Choose Revisit to drive back.')
        self.refresh()

    def edit(self, new):
        if new:
            self.live()
            self.frozen = self.node.survey.frame
        self.editing = True
        self.node.stop('Paused for tracing')
        self.line = []
        self.note.setText('Click along the crack, then Save trace. Live cancels.')

    def commit(self):
        if len(self.line) < 2:
            self.note.setText('Mark at least two points.')
            return
        _, depth, pos, _ = self.frozen
        try:
            item = measure(self.line, depth, pos)
            if item['length_mm'] < 0.1:
                raise ValueError('Trace is too short')
        except ValueError as exc:
            self.note.setText(str(exc))
            return
        status = 'corrected' if self.selected else 'added'
        key = self.node.survey.store(item, self.frozen, status, self.selected)
        self.selected = self.node.survey.records[key-1]
        self.decide(status)

    def decide(self, status):
        self.node.survey.review(self.selected, status)
        self.editing = False
        driver = getattr(self.node, 'driver', None)
        if getattr(driver, 'status', None) == 'Paused for tracing':
            driver.status = 'Ready'
        self.note.setText(f"Crack {self.selected['id']} • {status}")
        self.refresh()

    def revisit(self):
        item = self.selected
        self.node.go('Revisit', (max(.30, min(5.7, item['x']-.21)), item['u']))
        self.live()

    def export(self):
        path = self.node.survey.export()
        self.note.setText('Saved ' + str(path))
        self.note.setWordWrap(True)

    def refresh(self):
        n = self.node
        self.state.setText(f'{n.driver.status}     /     Depth {n.e.x:.2f} m     /     '
                           f'{len(n.e.cloud):,} map points')
        self.maps.update()
        for i, r in enumerate(n.survey.records):
            text = f"#{i+1:02d}    {r['length_mm']:.1f} mm    {r['status']}"
            if i >= self.list.count():
                self.list.addItem(text)
            elif text != self.list.item(i).text():
                self.list.item(i).setText(text)
        frame = self.frozen or n.survey.frame
        self.caption.setText('Trace editor' if self.editing else (
            f"Saved view   /   #{self.selected['id']:02d}" if self.selected
            else f'Live camera   /   Records  {len(n.survey.records)}'))
        for button in self.review_buttons + self.edit_buttons[:1]:
            button.setEnabled(bool(self.selected) and not self.editing)
        self.edit_buttons[1].setEnabled(n.survey.frame is not None)
        self.save_button.setEnabled(self.editing)
        if frame:
            pix = G.QPixmap.fromImage(image(frame[0]))
            line = self.line if self.editing else self.selected['pixels'] if self.selected else []
            if line:
                p = G.QPainter(pix)
                p.setPen(G.QPen(G.QColor('#ff6d49'), 2))
                p.drawPolyline(G.QPolygonF([C.QPointF(*pt) for pt in line]))
                for pt in line:
                    p.drawPoint(C.QPointF(*pt))
                p.end()
            self.camera.setPixmap(pix)

    def closeEvent(self, event):
        self.node.stop()
        super().closeEvent(event)


def application():
    # OpenCV wheels may export a different Qt plugin directory.
    os.environ.pop('QT_QPA_PLATFORM_PLUGIN_PATH', None)
    return W.QApplication.instance() or W.QApplication([])


def run(node):
    import rclpy
    app = application()
    ui = Console(node)
    ui.show()

    def poll():
        if not rclpy.ok():
            app.quit()
            return
        try:
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            app.quit()

    ros, refresh = C.QTimer(), C.QTimer()
    ros.timeout.connect(poll)
    refresh.timeout.connect(ui.refresh)
    ros.start(5)
    refresh.start(150)
    app.exec_()
