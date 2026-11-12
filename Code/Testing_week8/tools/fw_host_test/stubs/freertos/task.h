#pragma once
typedef void (*TaskFunction_t)(void *); typedef void *TaskHandle_t;
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t, const char *, uint32_t, void *, UBaseType_t, TaskHandle_t *, BaseType_t);
