"""Exercise route editing, replay and offline fallback on the local dashboard."""

import json

from playwright.sync_api import sync_playwright

with sync_playwright() as pw:
    browser = pw.chromium.launch(channel="msedge", headless=True)
    page = browser.new_page(viewport={"width": 1440, "height": 960})
    page.set_default_timeout(16000)
    errors = []
    page.on("pageerror", lambda e: (errors.append(str(e)), print(str(e), flush=True)))
    tiles = []

    def block_tile(route):
        tiles.append(route.request.url)
        route.abort()

    page.route("https://tile.openstreetmap.org/**", block_tile)
    page.goto("http://127.0.0.1:8050")

    def tab(name):
        page.get_by_role("button", name=name, exact=True).click()

    page.wait_for_selector("#play")
    tab("Map")
    page.click("#planRoute")
    page.wait_for_selector("#flightMap.planning")
    assert page.locator(".routePin").count() == 4
    page.screenshot(path="route-planner.png")
    page.locator("#flightMap").click(position={"x": 175, "y": 150})
    page.wait_for_selector('[aria-label="Remove waypoint 5"]')
    pin = page.locator(".routePin").last
    initial = page.locator('[aria-label="WP 05 east"]').input_value()
    box = pin.bounding_box()
    page.mouse.move(box["x"] + 12, box["y"] + 12)
    page.mouse.down()
    page.mouse.move(box["x"] + 85, box["y"] + 12, steps=10)
    page.mouse.up()
    assert initial != page.locator('[aria-label="WP 05 east"]').input_value()
    page.click('[aria-label="Remove waypoint 5"]')
    page.fill("#lat0", "53.351")
    page.press("#lat0", "Enter")
    assert "53.351000" in page.locator("#coords").inner_text()
    with page.expect_response("**/api/run") as request:
        page.click("#fly")
    data = request.value.json()
    assert len(data["arrivals"]) == 4, data.get("error")
    page.wait_for_selector(".aircraftPin")
    page.wait_for_timeout(350)
    assert 0 < float(page.locator("#seek").input_value()) < 2200
    page.fill("#seek", "1200")
    assert "WP 03" in page.locator("#leg").inner_text()
    assert page.locator(".routePin.reached").count() == 2
    assert "60.00" in page.locator("#clock").inner_text()
    page.screenshot(path="waypoint-map.png", full_page=True)
    tab("Replay")
    assert page.locator("#seek").input_value() == "1200"
    tab("Map")
    page.click("#follow")
    page.check("#gpsFix")
    assert "offset" in page.locator(".gpsReadout").inner_text()
    page.click("#fitRoute")
    page.locator("#stops button").last.click()
    assert "complete" in page.locator("#leg").inner_text()
    assert not tiles
    page.select_option("#basemap", "street")
    page.wait_for_function(
        "document.querySelector('#mapNotice').textContent.includes('unavailable')"
    )
    assert tiles
    with page.expect_download() as save:
        page.select_option("#save", "json")
    assert json.loads(save.value.path().read_text())["mission"] == data["mission"]
    page.set_input_files("#file", str(save.value.path()))
    page.wait_for_selector("#flightMap.planning")
    page.fill("#duration", "10")
    with page.expect_response("**/api/run") as short:
        page.click("#run")
    assert short.value.json()["arrivals"] == []
    page.wait_for_selector(".aircraftPin")
    assert page.locator("#stops button:disabled").count() == 4
    page.set_viewport_size({"width": 390, "height": 844})
    page.wait_for_timeout(400)
    assert page.evaluate("document.documentElement.scrollWidth") <= 390
    assert not errors, errors
    browser.close()
    print("Waypoint map passed")
