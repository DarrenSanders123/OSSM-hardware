#include "error.h"

#include "ossm/state/error.h"
#include "components/HeaderBar.h"
#include "services/display.h"
#include "services/stepper.h"
#include "ui.h"

namespace pages {

void drawError() {
    stepper->forceStop();
    showHeaderIcons = true;

    if (beginPage()) {
        ui::TextPage page = ui::pages::errorPage;
        page.body = errorState.message.c_str();
        ui::drawTextPage(display.getU8g2(), page);
        endPage();
    }
}

}  // namespace pages
