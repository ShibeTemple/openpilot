"""Bradley's menu: rows at the top of Network > Advanced Network Settings.

  Ghost Mode           no comma.ai traffic at all (starpilot/bradley/ghost.py); applies at reboot
  Settings status      the same green / yellow / red row as Bradley's menu, with RESTART / REBOOT
  Bradley Connect      your own server in place of comma connect: SET UP (address + pairing code), then SYNC
  Tailscale            optional, so the device reaches a tailnet-only server from any Wi-Fi: INSTALL, TURN ON,
                       SIGN IN (QR code), TURN OFF
One hook: system/ui/widgets/network.py, AdvancedNetworkSettings (tag "Bradley's menu").
"""
import threading
import time

from opendbc.car.mazda import bradley
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.layouts.settings import bradley as menu
from openpilot.starpilot.bradley import ghost
from openpilot.starpilot.bradley.connect import config as connect_config
from openpilot.starpilot.ui.raylib import rl
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import DialogResult, Widget
from openpilot.system.ui.widgets.button import IconButton
from openpilot.system.ui.widgets.confirm_dialog import alert_dialog
from openpilot.system.ui.widgets.list_view import ListItem, button_item, toggle_item

GHOST_DESCRIPTION = (
  "The device never contacts comma.ai." +
  "<ul><li><b>Off:</b> registration, drive uploads, athena (remote access), prime and pairing checks, comma's " +
  "navigation and GPS-assist proxies, OS images from comma's servers</li>" +
  "<li><b>Also off:</b> Konik, and StarPilot's usage statistics and crash reports (crash reports are still saved " +
  "on the device)</li>" +
  "<li><b>Still on:</b> software updates from GitHub, driving models, StarPilot's OS mirror, Galaxy, weather, maps, " +
  "and Bradley Connect</li></ul>" +
  "Applies at the next reboot. Nothing is deleted on comma's side: drives uploaded before stay in your comma connect " +
  "account until you delete them there.")
CONNECT_DESCRIPTION = (
  "Your own server instead of comma connect (tools/bradley_connect in this branch). With the car off, or on " +
  "with openpilot neither engaged nor steering, and on unmetered Wi-Fi, the device sends it each drive: logs, the small " +
  "road video, and the steering-watch counts. " +
  "Full-resolution video only for drives you pick in the web app." +
  "<br><br><b>SET UP:</b> on the server, open Devices > Add device; enter the server's address here, then the code " +
  "it shows. <b>SYNC:</b> sync now instead of within a minute.")
TAILSCALE_DESCRIPTION = (
  "Lets the device reach a server that is only on your tailnet, from any Wi-Fi. Installs Tailscale's own build into " +
  "/data/tailscale (nothing else on the device changes) and runs it in userspace mode: only Bradley Connect uses it, " +
  "and SSH to the device's Tailscale address works. <b>SIGN IN</b> shows a QR code: open it on your phone and " +
  "approve the device. Without Tailscale, the device syncs whenever it is on the same network as the server.")


def _ago(seconds: float) -> str:
  if seconds < 90:
    return "just now"
  if seconds < 3600:
    return f"{seconds / 60:.0f} min ago"
  if seconds < 86400 * 2:
    return f"{seconds / 3600:.0f} h ago"
  return f"{seconds / 86400:.0f} days ago"


class QrDialog(Widget):
  """Full-screen QR code for a link (Tailscale sign-in), refreshed while it is open."""

  def __init__(self, title: str, link_source, done_source):
    super().__init__()
    self._title = title
    self._link_source = link_source
    self._done_source = done_source
    self._link = ""
    self._texture = None
    self._close_btn = IconButton(gui_app.texture("icons/close.png", 80, 80))
    self._close_btn.set_click_callback(gui_app.pop_widget)

  def _update_state(self):
    try:
      if self._done_source():
        gui_app.pop_widget()
        return
      link = self._link_source() or ""
    except Exception:
      link = ""
    if link != self._link:
      self._link = link
      if self._texture is not None and self._texture.id != 0:
        rl.unload_texture(self._texture)
      self._texture = None
      if link:
        from openpilot.common.qrcode import make_texture
        try:
          self._texture = make_texture(link)
        except Exception:
          cloudlog.exception("bradley network: QR code failed")

  def _render(self, rect: rl.Rectangle):
    rl.clear_background(rl.Color(224, 224, 224, 255))
    margin = 70
    self._close_btn.render(rl.Rectangle(rect.x + margin - 20, rect.y + margin - 20, 120, 120))
    font, light = gui_app.font(FontWeight.BOLD), gui_app.font(FontWeight.NORMAL)
    x, y = rect.x + margin, rect.y + margin + 120
    width = rect.width / 2 - margin
    for line in wrap_text(font, tr(self._title), 70, int(width)):
      rl.draw_text_ex(font, line, rl.Vector2(x, y), 70, 0, rl.BLACK)
      y += 84
    y += 30
    steps = ("Open the code with your phone's camera.", "Sign in to Tailscale and approve this device.",
             "This screen closes by itself when it is connected.")
    for index, step in enumerate(steps, 1):
      for line in wrap_text(light, f"{index}. {tr(step)}", 47, int(width)):
        rl.draw_text_ex(light, line, rl.Vector2(x, y), 47, 0, rl.BLACK)
        y += 60
      y += 16
    size = min(rect.height - 2 * margin, rect.width / 2 - 2 * margin)
    qr = rl.Rectangle(rect.x + rect.width / 2 + margin, rect.y + (rect.height - size) / 2, size, size)
    if self._texture is not None:
      rl.draw_rectangle_rounded(qr, 0.1, 20, rl.WHITE)
      rl.draw_texture_pro(self._texture, rl.Rectangle(0, 0, self._texture.width, self._texture.height),
                          rl.Rectangle(qr.x + 20, qr.y + 20, qr.width - 40, qr.height - 40), rl.Vector2(0, 0), 0, rl.WHITE)
    else:
      rl.draw_rectangle_rounded(qr, 0.1, 20, rl.Color(200, 200, 200, 255))
      rl.draw_text_ex(light, tr("Waiting for Tailscale..."), rl.Vector2(qr.x + 40, qr.y + qr.height / 2 - 24), 47, 0,
                      rl.BLACK)


class BradleyNetwork:
  def __init__(self, keyboard):
    self._keyboard = keyboard
    self._busy = ""  # a background job's progress text
    self._alert = ""  # a background job's result, shown by the UI thread (raylib widgets are not thread-safe)
    from openpilot.starpilot.bradley.connect.tailscale import StatusPoller
    self._tailscale = StatusPoller()

  # ---- ghost mode ---------------------------------------------------------------------------------------------------
  def _ghost_changed(self, item, state: bool) -> None:
    if not menu._toggle_callback(item, bradley.GHOST_MODE, state, restart=False):
      return
    if state == ghost.active():
      return  # back to what is running: nothing to do
    menu._confirm(f"Ghost Mode turns {'on' if state else 'off'} when the device reboots.\n\nReboot now?", "REBOOT",
                  menu._reboot)

  def _show_pending_alert(self) -> None:
    if self._alert:
      message, self._alert = self._alert, ""
      gui_app.push_widget(alert_dialog(message))

  # ---- Bradley Connect ----------------------------------------------------------------------------------------------
  def connect_value(self) -> str:
    self._show_pending_alert()  # value sources run on the UI thread every frame the page is shown
    if self._busy:
      return self._busy
    cfg = connect_config.load()
    if not connect_config.paired(cfg):
      return tr("Not set up")
    status = connect_config.read_status() or {}
    state = status.get("state", "")
    name = cfg.get("server_name") or cfg["server"].split("://", 1)[-1]
    last = status.get("last_ok") or 0
    when = _ago(time.time() - last) if last else tr("not yet")  # noqa: TID251 last_ok is wall-clock
    if state == "syncing":
      return f"{name} · {status.get('message', 'syncing')}"
    if state in ("unreachable", "error", "waiting"):
      return f"{name} · {status.get('message', state)} · last sync {when}"
    return f"{name} · synced {when}"

  def _connect_action(self) -> None:
    if self._busy:
      return
    if connect_config.paired():
      connect_config.request_sync()
      self._busy = tr("Syncing...")
      threading.Timer(3.0, lambda: setattr(self, "_busy", "")).start()
      return
    self._ask_server()

  def _ask_server(self) -> None:
    def entered(result) -> None:
      if result != DialogResult.CONFIRM:
        return
      try:
        connect_config.normalize_server(self._keyboard.text)  # checks it; pair() tries https:// then http:// for a bare name
      except ValueError as e:
        gui_app.push_widget(alert_dialog(tr(str(e))))
        return
      self._ask_code(self._keyboard.text.strip())
    self._keyboard.reset(min_text_size=1)
    self._keyboard.set_title(tr("Bradley Connect server"), tr("e.g. 100.109.45.11:8444, comma.internal or 192.168.1.20:8640"))
    self._keyboard.set_text(connect_config.suggested_server())
    self._keyboard.set_callback(entered)
    gui_app.push_widget(self._keyboard)

  def _ask_code(self, server: str) -> None:
    def entered(result) -> None:
      if result != DialogResult.CONFIRM:
        return
      code = self._keyboard.text
      self._busy = tr("Pairing...")

      def work():
        from openpilot.starpilot.bradley.connect.daemon import pair
        try:
          cfg = pair(server, code)
          message = tr("Paired with ") + (cfg["server_name"] or server) + tr(". Drives sync on Wi-Fi with the car off or openpilot not engaged.")
          connect_config.request_sync()
        except Exception as e:
          message = str(e)
        self._busy, self._alert = "", message
      threading.Thread(target=work, daemon=True).start()
    self._keyboard.reset(min_text_size=4)
    self._keyboard.set_title(tr("Pairing code"), tr("On the server: Devices > Add device"))
    self._keyboard.set_text("")
    self._keyboard.set_callback(entered)
    gui_app.push_widget(self._keyboard)

  def _forget(self) -> None:
    def done() -> None:
      connect_config.forget()
    menu._confirm("Forget this Bradley Connect server?\n\nThe device stops syncing until you set it up again. " +
                  "Drives already on the server stay there.", "FORGET", done)

  # ---- Tailscale ----------------------------------------------------------------------------------------------------
  def tailscale_value(self) -> str:
    self._show_pending_alert()
    if self._busy.startswith("Tailscale"):
      return self._busy
    s = self._tailscale.get()
    state = s.get("state")
    return {"not_installed": tr("Not installed"), "off": tr("Off"), "starting": tr("Starting..."),
            "needs_login": tr("Sign-in needed") + (f" · {s['message']}" if s.get("message") else ""),
            "running": tr("Connected") + (f" · {s.get('name') or s.get('ip')}" if s.get("name") or s.get("ip") else ""),
            }.get(state, tr("Error") + (f" · {s.get('message')}" if s.get("message") else ""))

  def tailscale_button(self) -> str:
    state = self._tailscale.value.get("state")
    return {"not_installed": tr("INSTALL"), "off": tr("TURN ON"), "needs_login": tr("SIGN IN"),
            "starting": tr("TURN OFF"), "running": tr("TURN OFF")}.get(state, tr("TURN OFF"))

  def _tailscale_action(self) -> None:
    from openpilot.starpilot.bradley.connect import tailscale
    if self._busy:
      return
    state = self._tailscale.value.get("state")
    if state == "not_installed":
      menu._confirm("Install Tailscale?\n\nDownloads Tailscale's official build (about 30 MB) from pkgs.tailscale.com " +
                    "into /data/tailscale.", "INSTALL", self._install)
    elif state == "off":
      connect_config.save(tailscale=True)
      self._tailscale.value = {"state": "starting"}
    elif state == "needs_login":
      tailscale.login()
      gui_app.push_widget(QrDialog("Sign in to Tailscale", lambda: self._tailscale.get().get("url", ""),
                                   lambda: self._tailscale.value.get("state") == "running"))
    else:
      menu._confirm("Turn Tailscale off?\n\nThe device stays signed in; turning it on again reconnects.", "TURN OFF",
                    lambda: (connect_config.save(tailscale=False), setattr(self._tailscale, "value", {"state": "off"})))

  def _install(self) -> None:
    def work():
      from openpilot.starpilot.bradley.connect import tailscale
      try:
        version = tailscale.install(progress=lambda f: setattr(self, "_busy", f"Tailscale: downloading {f * 100:.0f}%"))
        connect_config.save(tailscale=True)
        self._tailscale.value = {"state": "starting"}
        message = tr("Tailscale ") + version + tr(" installed. Tap SIGN IN when it shows.")
      except Exception as e:
        cloudlog.exception("bradley network: tailscale install failed")
        message = tr("Tailscale install failed: ") + tailscale.install_error(e)
      self._busy, self._alert = "", message
    self._busy = "Tailscale: starting download"
    threading.Thread(target=work, daemon=True).start()

  # ---- rows ---------------------------------------------------------------------------------------------------------
  def items(self) -> list:
    holder = {}
    ghost_item = toggle_item(lambda: tr("Ghost Mode (no comma.ai)"), lambda: tr(GHOST_DESCRIPTION),
                             bradley.load()[bradley.GHOST_MODE],
                             callback=lambda state, h=holder: self._ghost_changed(h["item"], state), icon="chffr_wheel.png")
    holder["item"] = ghost_item

    connect = button_item(lambda: tr("Bradley Connect"), lambda: tr("SYNC") if connect_config.paired() else tr("SET UP"),
                          lambda: tr(CONNECT_DESCRIPTION), callback=self._connect_action)
    connect.action_item.set_value(self.connect_value)
    forget = button_item(lambda: tr("Bradley Connect Server"), lambda: tr("FORGET"), lambda: tr(CONNECT_DESCRIPTION),
                         callback=self._forget)
    forget.action_item.set_value(lambda: connect_config.load()["server"])
    forget.set_visible(lambda: connect_config.paired())

    tailscale_row = button_item(lambda: tr("Tailscale"), self.tailscale_button, lambda: tr(TAILSCALE_DESCRIPTION),
                                callback=self._tailscale_action)
    tailscale_row.action_item.set_value(self.tailscale_value)
    return [ghost_item, menu.status_item(), connect, forget, tailscale_row]


def network_items(keyboard) -> list[ListItem]:
  """Rows for the top of Advanced Network Settings."""
  try:
    return BradleyNetwork(keyboard).items()
  except Exception:
    cloudlog.exception("bradley network: rows unavailable")
    return []
