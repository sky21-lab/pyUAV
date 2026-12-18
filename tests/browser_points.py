"""Exercise the operating point workflow on the running local dashboard."""

import json

from playwright.sync_api import sync_playwright

with sync_playwright() as pw:
    browser = pw.chromium.launch(channel="msedge", headless=True)
    page = browser.new_page(viewport={"width": 1440, "height": 960})
    page.set_default_timeout(12000)
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.on("console", lambda msg: print(msg.text) if msg.type == "error" else None)
    page.on("response", lambda r: print(r.status, r.url) if "api/" in r.url else None)
    page.goto("http://127.0.0.1:8050")
    page.wait_for_selector("#play")

    def click_tab(name):
        page.get_by_role("button", name=name, exact=True).click()

    def save():
        with page.expect_download() as info:
            page.click("#savePoint")
        return info.value.path()

    def check_run(number):
        page.wait_for_function(
            f"document.querySelector('#message').textContent.includes('Run {number} complete')"
        )
        assert page.locator("#clock").inner_text().endswith("2.0 s")

    page.fill("#speed", "24")
    page.fill("#climb", "1")
    page.fill("#radius", "200")
    page.click("#solve")
    page.wait_for_selector("#designPoint")
    assert page.locator("#pointDuration").input_value() == "2"
    trimfile = save()
    data = json.loads(trimfile.read_text())
    assert data["trim"]["speed"] == 24 and not data["nodes"]
    page.fill("#pointPulse", "1")
    page.click("#openTest")
    check_run(2)
    page.click("#returnPoint")
    page.click("#designPoint")
    page.wait_for_selector("#node")
    assert page.locator("#node").input_value() == "24 m/s"
    page.click("#closedTest")
    check_run(3)
    page.click("#returnPoint")
    assert page.locator("#comparison tbody tr").count() == 2
    page.screenshot(path="point-comparison.png")
    page.select_option("#node", index=0)
    assert page.locator("#comparison tbody tr").count() == 0
    schedulefile = save()
    saved = json.loads(schedulefile.read_text())
    assert saved["trim"]["speed"] == 22
    page.set_input_files("#pointFile", str(trimfile))
    page.wait_for_selector("#designPoint")
    page.set_input_files("#pointFile", str(schedulefile))
    page.wait_for_selector("#node")
    assert page.locator("#node").input_value() == "22 m/s"
    page.screenshot(path="point-trim.png")
    page.fill("#pointPulse", "0")
    page.click("#closedTest")
    check_run(4)
    with page.expect_download() as info:
        page.select_option("#save", "json")
    run = json.loads(info.value.path().read_text())
    assert run["trim"]["x"] == saved["trim"]["x"]
    assert run["nodes"][0]["gain"] == saved["nodes"][0]["gain"]
    assert run["samples"][0][1:13] == saved["trim"]["x"]
    assert len(run["samples"]) == 41
    page.set_viewport_size({"width": 390, "height": 844})
    click_tab("Trim")
    page.wait_for_timeout(500)
    assert page.evaluate("document.documentElement.scrollWidth") <= 390
    assert not errors, errors
    print("Point tests passed")
    browser.close()
