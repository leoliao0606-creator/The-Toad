"""GTK3 target picker consuming a bounded in-process frame and result pair."""

import json
import signal
import threading
import time


def viewport(source_size, width, height):
    source_width, source_height = source_size
    scale = max(width / source_width, height / source_height)
    return scale, (width - source_width * scale) / 2, (height - source_height * scale) / 2


def hit_candidate(row, x, y, width, height):
    """Match the browser's topmost-first policy for overlapping boxes."""
    if not row or not row.get("fresh") or row.get("touch_target") or row.get("selected"):
        return None
    scale, left, top = viewport(row["source_size"], width, height)
    px, py = (x - left) / scale, (y - top) / scale
    hits = []
    for index, candidate in enumerate(row.get("touch_candidates", [])):
        x1, y1, x2, y2 = candidate["bbox"]
        if x1 <= px <= x2 and y1 <= py <= y2:
            hits.append(((x2 - x1) * (y2 - y1), -index, index))
    return min(hits)[2] if hits else None


class NativePreview:
    def __init__(self, selection, max_age_ms, log_path=None):
        self.selection = selection
        self.max_age_ms = max_age_ms
        self.log_path = log_path
        self.lock = threading.Lock()
        self.stopped = threading.Event()
        self.latest = None
        self.probe = None

    def publish(self, image, row):
        # Capture supplies a new array per frame. The renderer keeps its own reference.
        with self.lock:
            self.latest = image, dict(row)

    def close(self):
        with self.lock:
            self.latest = None

    def run(self, workload):
        import cairo
        import cv2
        import gi
        import numpy as np

        gi.require_version("Gtk", "3.0")
        gi.require_version("Gdk", "3.0")
        from gi.repository import Gdk, GLib, Gtk

        initialized, _ = Gtk.init_check([])
        if not initialized:
            raise RuntimeError("Native preview needs an active GTK display session")
        window = Gtk.Window(title="The Toad · Native Target Picker")
        overlay = Gtk.Overlay()
        canvas = Gtk.DrawingArea()
        overlay.add(canvas)
        footer = Gtk.Box(spacing=12)
        footer.set_halign(Gtk.Align.FILL)
        footer.set_valign(Gtk.Align.END)
        footer.set_margin_start(12)
        footer.set_margin_end(12)
        footer.set_margin_bottom(12)
        status = Gtk.Label(label="Waiting for camera", xalign=0)
        status.get_style_context().add_class("toad-status")
        footer.pack_start(status, False, False, 0)
        clear = Gtk.Button(label="Choose again")
        clear.set_size_request(132, 52)
        clear.get_style_context().add_class("toad-clear")
        footer.pack_end(clear, False, False, 0)
        overlay.add_overlay(footer)
        exit_button = Gtk.Button(label="Exit")
        exit_button.set_size_request(84, 52)
        exit_button.set_halign(Gtk.Align.END)
        exit_button.set_valign(Gtk.Align.START)
        exit_button.set_margin_top(12)
        exit_button.set_margin_end(12)
        exit_button.get_style_context().add_class("toad-exit")
        overlay.add_overlay(exit_button)
        window.add(overlay)
        style = Gtk.CssProvider()
        style.load_from_data(b"""
          .toad-status {background: rgba(14, 23, 20, 0.9); color: #f1f4eb;
            border-radius: 5px; padding: 8px 12px; font-weight: bold;}
          .toad-clear {background: #dcf89a; color: #18240d; font-weight: bold;}
          .toad-exit {background: rgba(14, 23, 20, 0.9); color: #f1f4eb; font-weight: bold;}
        """)
        Gtk.StyleContext.add_provider_for_screen(window.get_screen(), style, Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)

        displayed = rendered_key = None
        pixels = surface = surface_frame = None
        held = None
        painted_sequence = None
        awaiting_paint = None
        paint_handler = None
        errors = []
        notice = ""
        log = self.log_path.open("x", buffering=16384) if self.log_path else None

        def record(event, **values):
            if log:
                log.write(json.dumps(dict(event=event, **values)) + "\n")

        def snapshot():
            with self.lock:
                packet = self.latest
            if held:
                packet = held[1]
            if packet is None:
                return None
            image, row = packet
            current = self.selection.snapshot()
            fresh = dict(row)
            fresh["fresh"] = row["fresh"] and (time.monotonic() - row["capture_monotonic_s"]) * 1000 <= self.max_age_ms
            if fresh.get("selected") and not self.selection.is_current(fresh["selected"]):
                fresh["selected"] = None
            fresh["touch_target"] = current
            return image, fresh

        def tick(_, clock):
            nonlocal rendered_key
            packet = snapshot()
            if packet is not None:
                _, row = packet
                target = row.get("touch_target")
                key = row["sequence"], row["fresh"], target and target["logical_target_id"], notice
                if key == rendered_key:
                    return True
                rendered_key = key
                message = "Waiting for fresh video"
                if row["fresh"]:
                    if row.get("selected"):
                        message = "Tracking " + row["selected"]["label"]
                    elif target:
                        message = ("Confirming " if row["state"] == "confirming" else "Looking for ") + target["label"]
                    else:
                        message = "Tap an object to track" if row.get("touch_candidates") else "Looking for objects"
                status.set_text(notice or message)
                clear.set_visible(bool(target))
                canvas.queue_draw()
            return True

        def draw(widget, context):
            nonlocal displayed, pixels, surface, surface_frame, painted_sequence, awaiting_paint
            context.set_source_rgb(.055, .082, .078)
            context.paint()
            packet = snapshot()
            if packet is None:
                return False
            image, row = packet
            height, width = image.shape[:2]
            if surface_frame != row["sequence"]:
                if pixels is None or pixels.shape[:2] != (height, width):
                    pixels = np.empty((height, width, 4), dtype=np.uint8)
                    surface = cairo.ImageSurface.create_for_data(pixels, cairo.FORMAT_RGB24, width, height)
                surface.flush()
                cv2.cvtColor(image, cv2.COLOR_BGR2BGRA, dst=pixels)
                surface.mark_dirty()
                surface_frame = row["sequence"]
            size = widget.get_allocated_width(), widget.get_allocated_height()
            scale, left, top = viewport(row["source_size"], *size)
            context.save()
            context.translate(left, top)
            context.scale(scale, scale)
            context.set_source_surface(surface)
            context.paint()
            context.restore()
            selected = row.get("selected") if row["fresh"] else None
            choices = [selected] if selected else row.get("touch_candidates", [])
            if not row["fresh"] or (row.get("touch_target") and not selected):
                choices = []
            for candidate in sorted(choices, key=lambda item: -box_area(item["bbox"])):
                x1, y1, x2, y2 = candidate["bbox"]
                x1, x2 = max(1, left + x1 * scale), min(size[0] - 1, left + x2 * scale)
                y1, y2 = max(1, top + y1 * scale), min(size[1] - 1, top + y2 * scale)
                if x2 <= x1 or y2 <= y1:
                    continue
                context.set_line_width(2.5)
                context.set_source_rgb(*((.86, .97, .60) if selected else (.95, .96, .92)))
                context.rectangle(x1, y1, x2-x1, y2-y1)
                context.stroke()
                context.select_font_face("Sans")
                context.set_font_size(15)
                label = candidate["label"]
                text_width = context.text_extents(label)[2] + 12
                label_x = max(0, min(x1, size[0]-text_width))
                context.set_source_rgba(.05, .08, .06, .9)
                context.rectangle(label_x, y1, text_width, 22)
                context.fill()
                context.set_source_rgb(.96, .98, .94)
                context.move_to(label_x+6, y1+16)
                context.show_text(label)
            displayed = packet
            if painted_sequence != row["sequence"]:
                painted_sequence = row["sequence"]
                stamp = time.monotonic()
                if self.probe is not None:
                    self.probe.result(dict(row, preview_completed_monotonic_s=stamp))
                record("draw", sequence=painted_sequence, capture_s=row["capture_monotonic_s"],
                       output_s=row["processing_completed_monotonic_s"], draw_s=stamp)
                awaiting_paint = painted_sequence

            return False

        def after_paint(_):
            nonlocal awaiting_paint
            if awaiting_paint is not None:
                record("after-paint", sequence=awaiting_paint, present_proxy_s=time.monotonic())
                awaiting_paint = None

        def box_area(box):
            x1, y1, x2, y2 = box
            return (x2-x1)*(y2-y1)

        def press(event, key):
            nonlocal held
            if held or displayed is None:
                return False
            _, row = displayed
            index = hit_candidate(row, event.x, event.y, canvas.get_allocated_width(), canvas.get_allocated_height())
            if index is None:
                return False
            held = key, displayed, index, time.monotonic()
            return True

        def release(event, key, cancelled=False):
            nonlocal held, notice
            if not held or held[0] != key:
                return False
            _, packet, index, started = held
            held = None
            row = packet[1]
            if cancelled or hit_candidate(row, event.x, event.y, canvas.get_allocated_width(),
                                          canvas.get_allocated_height()) != index:
                return True
            accepted = self.selection.choose(row["sequence"], index, time.monotonic())
            notice = "" if accepted else "Target moved or expired. Try again."
            record("choose", sequence=row["sequence"], index=index, accepted=accepted,
                   label=row["touch_candidates"][index]["label"], pressed_s=started, handled_s=time.monotonic())
            return True

        def pointer_press(_, event):
            return event.button == 1 and press(event, "pointer")

        def pointer_release(_, event):
            return event.button == 1 and release(event, "pointer")

        def touch(_, event):
            key = event.get_event_sequence()
            if event.type == Gdk.EventType.TOUCH_BEGIN:
                return press(event, key)
            if event.type in (Gdk.EventType.TOUCH_END, Gdk.EventType.TOUCH_CANCEL):
                return release(event, key, event.type == Gdk.EventType.TOUCH_CANCEL)
            return bool(held and held[0] == key)

        def cancel_hold():
            nonlocal held
            held = None
            return False

        def clear_target(*_):
            nonlocal notice, held
            held = None
            self.selection.clear()
            notice = ""
            record("clear", handled_s=time.monotonic())

        def request_stop(*_):
            self.stopped.set()
            return True

        def work():
            try:
                workload()
            except BaseException as error:
                errors.append(error)
            finally:
                GLib.idle_add(Gtk.main_quit)

        def key_press(_, event):
            if event.keyval == Gdk.KEY_Escape:
                return request_stop()
            return False

        canvas.add_events(Gdk.EventMask.BUTTON_PRESS_MASK | Gdk.EventMask.BUTTON_RELEASE_MASK |
                          Gdk.EventMask.TOUCH_MASK)
        canvas.connect("draw", draw)
        canvas.connect("button-press-event", pointer_press)
        canvas.connect("button-release-event", pointer_release)
        canvas.connect("touch-event", touch)
        canvas.add_tick_callback(tick)
        clear.connect("clicked", clear_target)
        exit_button.connect("clicked", request_stop)
        window.connect("focus-out-event", lambda *_: cancel_hold())
        window.connect("delete-event", request_stop)
        window.connect("key-press-event", key_press)
        window.fullscreen()
        window.show_all()
        if log:
            paint_handler = canvas.get_frame_clock().connect("after-paint", after_paint)
        clear.hide()
        signals = [GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, sig, request_stop)
                   for sig in (signal.SIGINT, signal.SIGTERM)]
        worker = threading.Thread(target=work, name="toad-vision")
        worker.start()
        try:
            Gtk.main()
        finally:
            self.stopped.set()
            worker.join()
            if paint_handler is not None:
                canvas.get_frame_clock().disconnect(paint_handler)
            window.destroy()
            for signal_source in signals:
                GLib.source_remove(signal_source)
            if log:
                log.close()
        if errors:
            raise errors[0]
