"""Exercise parametric changes, camera controls and downloads in Edge."""

import json

from playwright.sync_api import sync_playwright

from fixedwing.printing import design_part

with sync_playwright() as pw:
    browser = pw.chromium.launch(channel="msedge", headless=True)
    page = browser.new_page(viewport={"width": 1370, "height": 920})
    page.set_default_timeout(25000)
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.goto("http://127.0.0.1:8050/designer")
    page.wait_for_selector("#stl:enabled")
    assert "63.4" in page.locator("#size").inner_text()
    page.screenshot(path="designer.png")
    page.fill("#dim_rise", "15")
    page.wait_for_selector("#stl:enabled")
    assert "18 mm" in page.locator("#size").inner_text()
    with page.expect_download() as save:
        page.click("#saveDesign")
    with page.expect_download() as stl:
        page.click("#stl")
    data = json.loads(save.value.path().read_text())
    assert data["dimensions"]["rise"] == 15
    assert stl.value.path().read_bytes() == design_part("mount", data["dimensions"]).stl
    for name in ["tray", "rib", "frame", "spacer"]:
        page.select_option("#template", name)
        page.wait_for_selector("#stl:enabled")
        for view in ["side", "bed", "top", "iso"]:
            page.click("#" + view)
    page.fill("#dim_height", "257")
    page.wait_for_function(
        "document.querySelector('#status').textContent.includes('exceeds')"
    )
    assert page.locator("#stl").is_disabled()
    page.set_input_files("#designFile", str(save.value.path()))
    page.wait_for_selector("#stl:enabled")
    assert page.locator("#dim_rise").input_value() == "15"
    page.set_viewport_size({"width": 390, "height": 844})
    page.wait_for_timeout(200)
    assert page.evaluate("document.documentElement.scrollWidth") <= 390
    page.set_viewport_size({"width": 1370, "height": 920})
    page.goto("http://127.0.0.1:8050/")
    page.wait_for_selector("#seek")
    page.fill("#seek", "150")

    def tab(name):
        page.get_by_role("button", name=name, exact=True).click()

    initial_pages = set(page.context.pages)
    tab("STL Designer")
    page.wait_for_selector("#stl:enabled")
    assert page.url == "http://127.0.0.1:8050/"
    assert set(page.context.pages) <= initial_pages
    assert not page.locator("#run").is_visible()
    page.screenshot(path="designer-tab.png", full_page=True)
    page.select_option("#template", "spacer")
    page.fill("#dim_height", "28")
    page.wait_for_selector("#stl:enabled")
    page.click("#side")
    tab("Replay")
    assert page.locator("#seek").input_value() == "150"
    assert page.locator("#run").is_visible()
    assert not page.locator("#workshop").is_visible()
    tab("STL Designer")
    assert page.locator("#dim_height").input_value() == "28"
    assert page.locator("#viewLabel").inner_text().startswith("Front")
    with page.expect_download() as exported:
        page.click("#stl")
    assert (
        exported.value.path().read_bytes() == design_part("spacer", {"height": 28}).stl
    )
    page.set_viewport_size({"width": 390, "height": 844})
    page.wait_for_timeout(200)
    assert page.evaluate("document.documentElement.scrollWidth") <= 390
    tab("Replay")
    assert page.locator("#seek").input_value() == "150"
    assert not errors, errors
    browser.close()
    print("Designer passed")
