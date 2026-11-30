//#include <TFT_esp.h>  // Include the TFT library

#define WF_WIDTH  256   // Width of the TFT display
#define WF_HEIGHT 29    // Number of lines for the waterfall
#define LINE_HEIGHT 1    // Height of each line (1 pixel)
#define UPDATE_INTERVAL 50  // Update interval in milliseconds

//TFT_esp tft;

// Buffer for storing the waterfall data
uint16_t waterfall[WF_HEIGHT][WF_WIDTH];

// Color map function (converts amplitude to color)
uint16_t amplitudeToColor(uint8_t amplitude) {
  // Convert amplitude (0-255) to RGB565 color
   uint8_t r = amplitude > 127 ? (amplitude - 127) * 2 : 0;
  uint8_t g = amplitude > 63 && amplitude <= 191 ? (amplitude - 63) * 2 : 0;
  uint8_t b = amplitude <= 127 ? amplitude * 2 : 0;
  return tft.color565(r, g, b);
}

// Initialize the waterfall buffer
void initWaterfall() {
  for (int y = 0; y < WF_HEIGHT; y++) {
    for (int x = 0; x < WF_WIDTH; x++) {
      waterfall[y][x] = tft.color565(0, 0, 0);  // Black
    }
  }
}

// Scroll the waterfall by one line
void scrollWaterfall(uint16_t *newLine) {
  for (int y = 0; y < WF_HEIGHT - 1; y++) {
    memcpy(waterfall[y], waterfall[y + 1], sizeof(waterfall[0]));
  }
  memcpy(waterfall[WF_HEIGHT - 1], newLine, sizeof(waterfall[0]));
}


// Function to shift the waterfall data
void scrollWaterfall() {
  for (int y = WF_HEIGHT - 1; y > 0; y--) {
    for (int x = 0; x < WF_WIDTH; x++) {
      waterfall[y][x] = waterfall[y - 1][x];
    }
  }
}

// Function to draw the waterfall on the screen
void drawWaterfall() {
  for (int y = 0; y < WF_HEIGHT; y++) {
    for (int x = 0; x < WF_WIDTH; x++) {
      tft.drawPixel(x, y, waterfall[y][x]);
    }
  }
}

void wfrefresh() {
  static unsigned long lastUpdateTime = 0;

  if (millis() - lastUpdateTime >= UPDATE_INTERVAL) {
    lastUpdateTime = millis();

    // Generate a new line of waterfall data
    uint16_t newLine[WF_WIDTH];
    for (int i = 0; i < WF_WIDTH; i++) {
      // Map your FFT amplitude values (0-255) to colors
      uint8_t amplitude = random(0, 256);  // Replace with your FFT data
      newLine[i] = amplitudeToColor(amplitude);
    }

    // Scroll the waterfall and add the new line
    scrollWaterfall();
    for (int x = 0; x < WF_WIDTH; x++) {
      waterfall[0][x] = newLine[x];
    }

    // Draw the updated waterfall
    drawWaterfall();
  }
}
