#include "help.h"

#include "components/HeaderBar.h"
#include "services/display.h"
#include "ui.h"

namespace pages {

void drawHelp() {
    showHeaderIcons = false;

    if (beginPage()) {
        ui::drawTextPage(display.getU8g2(), ui::pages::helpPage);
        endPage();
    }
}

}  // namespace pages
