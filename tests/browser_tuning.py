"""Exercise the local tuning UI against a fresh server on an ephemeral port."""

from threading import Thread

from playwright.sync_api import sync_playwright
from werkzeug.serving import make_server

from app import app


def test_controls(page):
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.wait_for_selector("#play")
    assert page.locator("#mode option").all_text_contents() == [
        "Scheduled LQR",
        "Optimized LQR",
        "Manual PID",
        "Optimized PID",
        "LQG",
        "Robust H∞",
        "Open loop",
    ]
    page.get_by_role("button", name="Gain schedule").click()
    page.fill("#speed_rate", "0.5")
    page.fill("#height_rate", "1.5")
    page.fill("#heading_rate", "3")
    page.select_option("#tuneChannel", "heading")
    assert "aileron" in page.inner_text("#specNotes")
    page.select_option("#tuneChannel", "altitude")
    page.fill("#spec-rise", "1.65")
    with page.expect_response("**/api/point/tune") as response:
        page.click("#optimizeGains")
    result = response.value.json()
    assert result["tuning"]["targets"]["rise"] == 1.65
    assert result["tuning"]["weights"]
    page.wait_for_selector("#tuneResults")
    assert page.locator("#tuneResults tbody tr").count() == 4
    assert page.locator("#stepPlot").evaluate("e => e.width") > 0
    page.screenshot(path="tuning.png", full_page=True)
    page.set_viewport_size({"width": 390, "height": 844})
    assert page.evaluate("document.documentElement.scrollWidth") <= 390
    with page.expect_response("**/api/point/simulate") as response:
        page.click("#flyGains")
    replay = response.value.json()
    assert replay["nodes"][0]["gain"] == result["nodes"][0]["gain"]
    assert replay["scenario"]["heading_rate"] == 3
    assert replay["scenario"]["height_rate"] == 1.5
    assert replay["scenario"]["speed_rate"] == 0.5
    page.wait_for_selector("#play")
    page.set_viewport_size({"width": 1440, "height": 960})
    page.select_option("#mode", "optimized")
    assert page.input_value("#flight-spec-rise") == "1.65"
    with page.expect_response("**/api/run") as response:
        page.click("#run")
    assert response.value.json()["tuning"]["controller"] == "lqr"
    page.wait_for_selector("#play")
    page.select_option("#mode", "optimized_pid")
    page.fill("#pid-altitude0", "0.05")
    page.fill("#flight-spec-rise", "1.5")
    page.screenshot(path="pid-controls.png")
    with page.expect_response("**/api/run") as response:
        page.click("#run")
    optimized = response.value.json()
    assert optimized["tuning"]["controller"] == "pid"
    assert optimized["initial_pid"]["altitude"][0] == 0.05
    assert optimized["pid"] != optimized["initial_pid"]
    page.get_by_role("button", name="Gain schedule").click()
    page.wait_for_selector("#tuneResults")
    with page.expect_download() as download:
        page.select_option("#save", "json")
    page.click("#usePID")
    assert page.input_value("#mode") == "pid"
    assert page.is_hidden("#flightTargets")
    with page.expect_response("**/api/run") as response:
        page.click("#run")
    assert response.value.json()["pid"] == optimized["pid"]
    page.set_input_files("#file", str(download.value.path()))
    page.wait_for_function("document.querySelector('#mode').value === 'optimized_pid'")
    assert page.input_value("#pid-altitude0") == "0.05"
    for mode, field, value in [
        ("lqg", "lqg_noise", "1.5"),
        ("hinf", "hinf_margin", "1.2"),
    ]:
        page.select_option("#mode", mode)
        assert page.is_hidden("#pidControls") and page.is_hidden("#flightTargets")
        page.fill("#" + field, value)
        with page.expect_response("**/api/run") as response:
            page.click("#run")
        result = response.value.json()
        assert result["advanced"]["scale"] == float(value)
        page.get_by_role("button", name="Gain schedule").click()
        with page.expect_response("**/api/point/tune") as response:
            page.get_by_role("button", name="Compare with LQR").click()
        comparison = response.value.json()
        assert comparison["tuning"]["controller"] == mode
        assert comparison["nodes"][0]["gain"] == result["nodes"][0]["gain"]
        page.wait_for_selector("#tuneResults")
        page.screenshot(path=f"{mode}-comparison.png", full_page=True)
    page.set_viewport_size({"width": 390, "height": 844})
    assert page.evaluate("document.documentElement.scrollWidth") <= 390
    assert not errors


if __name__ == "__main__":
    with make_server("127.0.0.1", 0, app) as server, sync_playwright() as pw:
        Thread(target=server.serve_forever, daemon=True).start()
        browser = pw.chromium.launch(channel="msedge", headless=True)
        page = browser.new_page(viewport={"width": 1440, "height": 960})
        try:
            page.goto(f"http://127.0.0.1:{server.server_port}")
            test_controls(page)
        finally:
            browser.close()
            server.shutdown()
