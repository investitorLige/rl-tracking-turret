# Jarvis ESP-IDF detector

- ESP32-S3, ESP-IDF 5.5.x, ESP-DL, C++17.
- Keep camera and board setup in main/inputs.* and inference in main/app_main.cpp.
- Preserve Waveshare pins, especially PCLK=41 / D7=21, and explicit RGB565 byte order.
- One task owns camera frames and detector. Return frames after inference.
- Use FreeRTOS delays for waits in this IDF project.
- Validate with idf.py build and idf.py size when SDK/dependencies are available.
- Do not flash unless explicitly requested. Report build and hardware evidence separately.
- Do not add credentials or unrelated networking/audio/actuator features.
