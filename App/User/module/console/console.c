/************************************************************************************
* @file     : console.c
* @brief    : Console command processing (core).
* @details  : Reads the console input through the port and dispatches complete
*             command lines to registered handlers. Main-loop context only.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "console.h"

#include <stddef.h>

#include "log.h"

static const char *const gConsoleTag = "console";
static char gConsoleCommandBuffer[CONSOLE_COMMAND_MAX_LENGTH];
static uint32_t gConsoleCommandLength = 0U;
static bool gConsoleDiscardLine = false;
static char gConsolePreviousChar = '\0';
static const stConsoleCommand *gConsoleRegisteredCommands[CONSOLE_REGISTERED_COMMAND_MAX];
static uint32_t gConsoleRegisteredCommandCount = 0U;

/**
* @brief  : Argument separator test.
* @param  : value Character to test.
* @return : true for space or tab.
**/
static bool consoleIsSpace(char value) {
    return (value == ' ') || (value == '\t');
}

/**
* @brief  : Check whether a command line starts with a command name.
* @param  : command Trimmed command line.
* @param  : name    Registered command name.
* @return : true when the first word of command equals name.
**/
static bool consoleCommandNameEqual(const char *command, const char *name) {
    uint32_t lIndex = 0U;

    if ((command == NULL) || (name == NULL)) {
        return false;
    }

    while ((command[lIndex] != '\0') && (name[lIndex] != '\0')) {
        if (command[lIndex] != name[lIndex]) {
            return false;
        }
        lIndex++;
    }

    return (name[lIndex] == '\0') &&
           ((command[lIndex] == '\0') || consoleIsSpace(command[lIndex]));
}

/**
* @brief  : Skip the command name and call the handler with the arguments.
* @param  : entry   Matched command.
* @param  : command Trimmed command line.
* @return : Handler status.
**/
static int8_t consoleRunCommand(const stConsoleCommand *entry, char *command) {
    char *lArguments = command;

    while ((*lArguments != '\0') && !consoleIsSpace(*lArguments)) {
        lArguments++;
    }
    while (consoleIsSpace(*lArguments)) {
        lArguments++;
    }

    return entry->handler(lArguments);
}

/**
* @brief  : Strip leading and trailing separators in place.
* @param  : command NUL-terminated line.
* @return : Start of the trimmed line, NULL for a NULL input.
**/
static char *consoleTrimCommand(char *command) {
    char *lStart = command;
    char *lEnd;

    if (command == NULL) {
        return NULL;
    }

    while (consoleIsSpace(*lStart)) {
        lStart++;
    }

    lEnd = lStart;
    while (*lEnd != '\0') {
        lEnd++;
    }
    while ((lEnd > lStart) && consoleIsSpace(*(lEnd - 1))) {
        lEnd--;
    }
    *lEnd = '\0';

    return lStart;
}

/**
* @brief  : Find and run the command for one complete line.
* @param  : command NUL-terminated line.
* @return : None
**/
static void consoleDispatchCommand(char *command) {
    uint32_t lIndex;
    char *lCommand = consoleTrimCommand(command);

    if ((lCommand == NULL) || (lCommand[0] == '\0')) {
        return;
    }

    for (lIndex = 0U; lIndex < gConsoleRegisteredCommandCount; lIndex++) {
        if (consoleCommandNameEqual(lCommand, gConsoleRegisteredCommands[lIndex]->name)) {
            if (consoleRunCommand(gConsoleRegisteredCommands[lIndex], lCommand) != CONSOLE_STATUS_OK) {
                LOG_W(gConsoleTag, "command failed: %s", lCommand);
            }
            return;
        }
    }

    LOG_W(gConsoleTag, "unknown command: %s", lCommand);
}

/**
* @brief  : Register a command.
* @param  : command Descriptor; must stay valid for the console lifetime.
* @return : CONSOLE_STATUS_OK (also when the same descriptor is registered again),
*           CONSOLE_STATUS_INVALID_ARGUMENT, CONSOLE_STATUS_DUPLICATE or CONSOLE_STATUS_FULL.
* @note   : Main-loop context only.
**/
int8_t consoleRegisterCommand(const stConsoleCommand *command) {
    uint32_t lIndex;

    if ((command == NULL) || (command->name == NULL) || (command->name[0] == '\0') ||
        (command->description == NULL) || (command->handler == NULL)) {
        return CONSOLE_STATUS_INVALID_ARGUMENT;
    }

    for (lIndex = 0U; lIndex < gConsoleRegisteredCommandCount; lIndex++) {
        if (gConsoleRegisteredCommands[lIndex] == command) {
            return CONSOLE_STATUS_OK;
        }
        if (consoleCommandNameEqual(command->name, gConsoleRegisteredCommands[lIndex]->name)) {
            return CONSOLE_STATUS_DUPLICATE;
        }
    }

    if (gConsoleRegisteredCommandCount >= CONSOLE_REGISTERED_COMMAND_MAX) {
        return CONSOLE_STATUS_FULL;
    }

    gConsoleRegisteredCommands[gConsoleRegisteredCommandCount++] = command;
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : Log every registered command with its description.
* @param  : None
* @return : None
* @note   : Main-loop context only.
**/
void consoleShowHelp(void) {
    uint32_t lIndex;

    LOG_I(gConsoleTag, "registered commands:");
    for (lIndex = 0U; lIndex < gConsoleRegisteredCommandCount; lIndex++) {
        LOG_I(gConsoleTag, "  %s - %s", gConsoleRegisteredCommands[lIndex]->name,
              gConsoleRegisteredCommands[lIndex]->description);
    }
}

/**
* @brief  : Echo typed input back to the console link; the default build leaves this to the host.
* @param  : text   Bytes to echo.
* @param  : length Length in byte.
* @return : None
**/
static void consoleEcho(const char *text, uint32_t length) {
#if CONSOLE_ECHO_ENABLE
    (void)portConsoleWrite((const uint8_t *)text, length);
#else
    (void)text;
    (void)length;
#endif
}

/**
* @brief  : Feed one input character into the line editor.
* @param  : value Input character.
* @return : None
**/
static void consolePushChar(char value) {
    char lPrevious = gConsolePreviousChar;

    gConsolePreviousChar = value;
    if ((value == '\n') && (lPrevious == '\r')) {
        return;
    }

    if ((value == '\r') || (value == '\n')) {
        consoleEcho("\r\n", 2U);
        if (!gConsoleDiscardLine) {
            gConsoleCommandBuffer[gConsoleCommandLength] = '\0';
            consoleDispatchCommand(gConsoleCommandBuffer);
        }
        gConsoleCommandLength = 0U;
        gConsoleDiscardLine = false;
        return;
    }

    /* After an overflow the rest of the line is dropped, so its tail never runs as a command. */
    if (gConsoleDiscardLine) {
        return;
    }

    if ((value == '\b') || (value == (char)0x7F)) {
        if (gConsoleCommandLength > 0U) {
            gConsoleCommandLength--;
            consoleEcho("\b \b", 3U);
        }
        return;
    }

    if (gConsoleCommandLength >= (CONSOLE_COMMAND_MAX_LENGTH - 1U)) {
        gConsoleDiscardLine = true;
        LOG_W(gConsoleTag, "command too long");
        return;
    }

    gConsoleCommandBuffer[gConsoleCommandLength++] = value;
    consoleEcho(&value, 1U);
}

/**
* @brief  : Read all pending input and run every complete line.
* @param  : None
* @return : None
* @note   : Call periodically from one task (background). Main-loop context only.
**/
void consoleProcess(void) {
    uint8_t lReadBuffer[CONSOLE_READ_CHUNK_SIZE];
    uint32_t lReadLength;
    uint32_t lIndex;

    do {
        lReadLength = portConsoleRead(lReadBuffer, (uint32_t)sizeof(lReadBuffer));
        if (lReadLength > (uint32_t)sizeof(lReadBuffer)) {
            lReadLength = (uint32_t)sizeof(lReadBuffer);
        }
        for (lIndex = 0U; lIndex < lReadLength; lIndex++) {
            consolePushChar((char)lReadBuffer[lIndex]);
        }
    } while (lReadLength == (uint32_t)sizeof(lReadBuffer));
}

/**
* @brief  : Busy-wait until the console link holds at most maxPending unsent bytes.
* @param  : maxPending Accepted backlog in byte; 0 waits until everything is sent.
* @param  : timeoutMs  Upper bound for the wait in ms.
* @return : CONSOLE_STATUS_OK or CONSOLE_STATUS_TIMEOUT.
* @note   : Main-loop context only (needs the running tick). Blocks every task, so
*           use it only before a reset or around bulk output.
**/
int8_t consoleDrain(uint32_t maxPending, uint32_t timeoutMs) {
    const uint32_t lStartMs = portConsoleGetTickMs();

    while (portConsolePending() > maxPending) {
        if ((uint32_t)(portConsoleGetTickMs() - lStartMs) >= timeoutMs) {
            return CONSOLE_STATUS_TIMEOUT;
        }
    }

    return CONSOLE_STATUS_OK;
}

/**************************End of file********************************/
