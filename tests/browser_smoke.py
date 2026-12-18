"""Run with the dashboard running on localhost and Playwright installed."""

from playwright.sync_api import sync_playwright

with sync_playwright() as pw:
    browser = pw.chromium.launch(channel="msedge", headless=True)
    page = browser.new_page(viewport={"width": 1440, "height": 960})
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.on("console", lambda msg: print(msg.text) if msg.type == "error" else None)
    page.goto("http://127.0.0.1:8050")
    page.wait_for_selector("#play", timeout=45000)
    print(page.locator("#message").inner_text(), errors)
    page.screenshot(path="dashboard.png")
    page.click("#play", timeout=3000)
    page.wait_for_timeout(350)
    page.click("#play")
    assert float(page.locator("#seek").input_value()) < 100
    for name in ["Trim", "Linear models", "Gain schedule", "Validation", "Replay"]:
        page.get_by_role("button", name=name, exact=True).click()
        if name == "Linear models":
            page.select_option("#model", "lateral")
            page.select_option("#letter", "B")
            assert "5 × 2" in page.locator("#content").inner_text()
        if name == "Gain schedule":
            page.select_option("#node", index=0)
    page.select_option("#preset", label="Climbing orbit")
    page.get_by_role("button", name="Airframe").click()
    page.fill("#mass", "14.2")
    page.click("#run")
    page.wait_for_function(
        "document.querySelector('#message').textContent.includes('Run 2 complete')",
        timeout=45000,
    )
    with page.expect_download() as info:
        page.select_option("#save", "json")
    page.set_input_files("#file", str(info.value.path()))
    page.click("#run")
    page.wait_for_function(
        "document.querySelector('#message').textContent.includes('Run 3 complete')",
        timeout=45000,
    )
    page.set_viewport_size({"width": 390, "height": 844})
    page.wait_for_timeout(400)
    print("mobile", page.evaluate("document.documentElement.scrollWidth"), errors)
    assert page.evaluate("document.documentElement.scrollWidth") <= 390
    assert not errors
    browser.close()
