#include "AboutDialog.h"
#include "Fonts.h"
#include "glow/Glow.h"
#include "livewdf.h"

namespace livewdf::editor {

AboutDialog::AboutDialog(Mode mode) : mode_(mode) {
    auto addButton = [this](juce::TextButton& button, juce::Colour fill, juce::Colour text,
                            std::function<void()> onClick) {
        button.setColour(juce::TextButton::buttonColourId, fill);
        button.setColour(juce::TextButton::textColourOffId, text);
        button.onClick = std::move(onClick);
        addAndMakeVisible(button);
    };
    const auto openGithub = [] { juce::URL("https://github.com/Yahiake").launchInDefaultBrowser(); };
    const juce::Colour buttonFill(0xFF1E2530), linkText(0xFFCBD5E1);
    addButton(closeBtn_, juce::Colours::transparentBlack, glow::getColourNormal(), [this] { close(); });
    addButton(githubBtn_, buttonFill, glow::getColourAccent(), openGithub);
    addButton(docBtn_, buttonFill, linkText, openGithub);
    addButton(licenseBtn_, buttonFill, linkText, [] {
        juce::AlertWindow::showMessageBoxAsync(
            juce::MessageBoxIconType::InfoIcon,
            "LiveWDF License",
            "LiveWDF is developed independently by Yahia Kemari.\n"
            "Released under the GNU Affero General Public License v3 (AGPLv3).\n\n"
            "Third-Party Notices:\n"
            "- JUCE Framework (GPLv3 / Commercial)\n"
            "- Inter & IBM Plex Mono fonts (SIL Open Font License 1.1)");
    });

    if (mode_ == Mode::Keys)
    {
        // The keyboard card has nothing to click through: it is for reading,
        // and its close button is the one control it needs.
        githubBtn_.setVisible(false);
        docBtn_.setVisible(false);
        licenseBtn_.setVisible(false);
    }
}

void AboutDialog::show(juce::Component* parent, Mode mode) {
    if (parent == nullptr) return;
    auto* dialog = new AboutDialog(mode);
    dialog->setBounds(parent->getLocalBounds());
    parent->addAndMakeVisible(dialog);
    dialog->grabKeyboardFocus();
}

void AboutDialog::paint(juce::Graphics& g) {
    paintCard(g);

    const int pad = 28;
    const int x = cardBounds_.getX() + pad;
    const int width = cardBounds_.getWidth() - 2 * pad;
    int y = cardBounds_.getY() + pad;
    const juce::Colour muted(0xFF8B9BB4);

    auto text = [&](const juce::String& s, const juce::Font& font, juce::Colour colour,
                    int h, int w = 0, int dx = 0) {
        g.setFont(font);
        g.setColour(colour);
        g.drawText(s, x + dx, y, w > 0 ? w : width, h, juce::Justification::left);
    };
    auto divider = [&](int above, int below) {
        y += above;
        g.setColour(juce::Colour(0xFF232A36));
        g.drawHorizontalLine(y, static_cast<float>(x), static_cast<float>(x + width));
        y += below;
    };

    const bool keys = mode_ == Mode::Keys;
    const bool editor = mode_ == Mode::Editor;
    text(keys ? "Keyboard" : editor ? "LiveWDF Editor" : "LiveWDF",
         Fonts::bold(20.0f), juce::Colours::white, 26, width - 40);
    y += 28;
    text(keys     ? "Every shortcut the sheet answers to."
         : editor ? "Design. Explore. Understand analog circuits."
                  : "Analog circuits. Real-time audio.",
         Fonts::semiBold(13.5f), glow::getColourAccent(), 20);
    divider(26, keys ? 16 : 14);

    if (keys)
    {
        // Two columns, not sentences: the answer to "what does Ctrl+D do"
        // should be one glance. The keys are set in mono -- they are *text* the
        // sheet answers to, and mono is how the sheet itself prints text.
        struct Row { const char* key; const char* what; };
        const Row rows[] = {
            {"S / W / X", "select · wire · delete tool"},
            {"F", "fit the sheet to the drawing"},
            {"Esc", "back to select, clear selection"},
            {"part letter", "arm that part from the palette"},
            {"digits + Enter", "set the selected part's value"},
            {"Ctrl+Z / Ctrl+Shift+Z / Ctrl+Y", "undo · redo"},
            {"Ctrl+D / Ctrl+R / Ctrl+F", "duplicate · rotate (Space) · flip"},
            {"Ctrl+C / Ctrl+X / Ctrl+V", "copy · cut · paste"},
            {"middle-click", "clone what is under the pointer"},
            {"right-click while placing", "cancel, back to select"},
            {"right-drag", "pan the sheet"},
            {"wheel", "zoom about the pointer"},
        };
        const int keyW = 224;
        for (const auto& row : rows)
        {
            text(row.key, Fonts::monoSemiBold(12.0f), juce::Colour(0xFFE6EDF5), 16, keyW);
            text(row.what, Fonts::medium(11.5f), muted, 16, width - keyW - 10, keyW + 10);
            y += 22;
        }

        // Footer: the two parts of the value gesture that are easy to lose.
        divider(12, 12);
        text("a number commits on Enter -- Esc or a click drops it", Fonts::medium(11.5f), muted, 16);
        return;
    }

    g.setFont(Fonts::medium(12.5f));
    g.setColour(juce::Colour(0xFFCBD5E1));
    const juce::String bodyText = editor
        ? "LiveWDF is an analog circuit design and simulation environment built around Wave Digital Filter techniques.\n\n"
          "Build circuits, explore component models, and investigate the behavior of analog networks through an interactive schematic workspace.\n\n"
          "From passive components to nonlinear semiconductor and vacuum-tube models, LiveWDF brings circuit construction and simulation together in one environment."
        : "LiveWDF brings circuit-based analog simulation into the audio domain.\n\n"
          "Powered by the LiveWDF Wave Digital Filter engine, the plugin allows analog circuit behavior to be explored and processed directly within your audio workflow.\n\n"
          "Built with a focus on nonlinear circuit modeling, numerical accuracy, and real-time performance.";
    g.drawFittedText(bodyText, {x, y, width, 125}, juce::Justification::topLeft, 10);
    y += 130;

    const juce::Rectangle<float> authorRect(static_cast<float>(x), static_cast<float>(y),
                                            static_cast<float>(width), 34.0f);
    g.setColour(juce::Colour(0xFF0F1217));
    g.fillRoundedRectangle(authorRect, 6.0f);
    g.setColour(juce::Colour(0xFF222B38));
    g.drawRoundedRectangle(authorRect, 6.0f, 1.0f);
    g.setFont(Fonts::semiBold(13.0f));
    g.setColour(juce::Colours::white);
    g.drawText("Developed independently by Yahia Kemari.", authorRect.toNearestInt(), juce::Justification::centred);

    divider(44, 12);
    text(juce::String("Version: ") + livewdf::version(), Fonts::monoSemiBold(12.0f), muted, 20, 200);
    y += 20;
    text("(C) 2026 Yahia Kemari  |  GNU AGPLv3", Fonts::medium(11.5f), muted, 20);
}

void AboutDialog::resized() {
    placeCard(560, 430);
    closeBtn_.setBounds(cardBounds_.getRight() - 36, cardBounds_.getY() + 12, 24, 24);

    const int pad = 28;
    const int btnY = cardBounds_.getBottom() - 44;
    const int btnW = 100;
    githubBtn_.setBounds(cardBounds_.getRight() - pad - btnW, btnY, btnW, 28);
    docBtn_.setBounds(cardBounds_.getRight() - pad - 2 * btnW - 8, btnY, btnW + 10, 28);
    licenseBtn_.setBounds(cardBounds_.getRight() - pad - 3 * btnW - 16, btnY, btnW - 15, 28);
}

}  // namespace livewdf::editor
