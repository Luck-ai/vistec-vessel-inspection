"""Script real Qt controls on disposable copies of the length-drive records."""

import csv
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import numpy as np
from PyQt5.QtCore import QPoint, Qt
from PyQt5.QtTest import QTest

from inspection_simulation.survey import Survey
from inspection_simulation.window import Console


def review(estimate, original, driver, capture):
    requests = []
    with TemporaryDirectory() as folder:
        survey = Survey(folder)
        survey.frame = original.frame
        survey.covered = original.covered.copy()
        for record in original.records:
            survey.store(dict(record), original.get_frame(record), 'pending')
        node = SimpleNamespace(e=estimate, survey=survey, driver=driver, stop=driver.stop,
                               go=lambda mode, goal: requests.append((mode, goal)))
        ui = Console(node)
        ui.show()

        def show(message, frames=26, button=None):
            ui.note.setText(message)
            if button:
                button.setStyleSheet('background:#00796e;color:white')
            capture(ui, frames)
            if button:
                button.setStyleSheet('')

        def select(item):
            ui.pick(ui.list.item(item['id']-1))

        def click(button, label):
            assert button.isEnabled()
            show(label, 15, button)
            button.click()

        accepted = min(survey.records, key=lambda r: abs(r['x']-.98))
        other = next(r for r in survey.records if r is not accepted)
        select(accepted)
        show('Scripted review   /   Compare the automatic trace with the saved image.', 36)
        click(ui.review_buttons[0], 'Accept finding #02 (first along the floor weld).')
        show('Accepted   /   The confirmed finding turns green on both maps.')
        select(other)
        click(ui.edit_buttons[0], 'Correct a second finding by redrawing its centreline.')
        # Simulate an inspector tracing a few representative points.
        points = other['pixels']
        for i in np.linspace(0, len(points)-1, 8, dtype=int):
            x, y = points[i]
            QTest.mouseClick(ui.camera, Qt.LeftButton, pos=QPoint(round(x), round(y)))
            show('Trace editor   /   Place points along the visible crack.', 5)
        click(ui.save_button, 'Save the edited trace and recalculate its length.')
        assert other['status'] == 'corrected'
        show(f"Correction saved   /   New length {other['length_mm']:.1f} mm.")
        click(ui.export_button, 'Export only reviewed and confirmed findings.')
        with (Path(folder)/'confirmed.csv').open() as stream:
            rows = list(csv.DictReader(stream))
        assert sorted(r['status'] for r in rows) == ['accepted', 'corrected']
        show('confirmed.csv   /   2 records with XYZ, length, image, time and decision.', 40)
        select(accepted)
        click(ui.review_buttons[2], 'Revisit the accepted finding from a fresh start.')
        mode, goal = requests.pop()
        assert mode == 'Revisit'
        ui.hide()
        return goal
