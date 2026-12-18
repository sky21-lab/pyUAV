"""Use the local dashboard to test the feedback selector and sensor replay."""

import json

from playwright.sync_api import sync_playwright

with sync_playwright() as pw:
    browser = pw.chromium.launch(channel="msedge", headless=True)
    page = browser.new_page(viewport={"width": 1440, "height": 960})
    page.set_default_timeout(12000)
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.goto("http://127.0.0.1:8050")

    def tab(name):
        page.get_by_role("button", name=name, exact=True).click()

    page.wait_for_selector("#play")
    tab("Sensors")
    tab("Fusion")
    page.wait_for_selector("#fusionTime")
    page.screenshot(path="fusion.png", full_page=True)
    assert "Error-state EKF" in page.locator("#content").inner_text()
    page.select_option("#signalView", "error")
    page.fill("#fusionTime", "150")
    assert page.locator("#sensorTime").inner_text() == "7.50 s"
    page.select_option("#cfg_feedback", "complementary")
    page.select_option("#cfg_gps_hz", "1")
    page.fill("#cfg_seed", "63")
    with page.expect_response("**/api/run") as info:
        page.click("#run")
    data = info.value.json()
    assert data["fusion"]["controller_input"] == "complementary"
    assert data["fusion"]["sample_counts"]["gps"] == 31
    page.wait_for_selector("#sensorTime")
    tab("Gain schedule")
    with page.expect_response("**/api/point/simulate") as point:
        page.click("#closedTest")
    assert point.value.json()["fusion"]["controller_input"] == "complementary"
    page.wait_for_selector("#returnPoint")
    with page.expect_download() as save:
        page.select_option("#save", "json")
    assert json.loads(save.value.path().read_text())["sensors"]["seed"] == 63
    page.click("#resetSensors")
    page.set_input_files("#file", str(save.value.path()))
    page.wait_for_function("document.querySelector('#cfg_seed').value==='63'")
    tab("Fusion")
    page.set_viewport_size({"width": 390, "height": 844})
    page.wait_for_timeout(400)
    assert page.evaluate("document.documentElement.scrollWidth") <= 390
    assert not errors, errors
    browser.close()
    print("Sensor dashboard passed")
