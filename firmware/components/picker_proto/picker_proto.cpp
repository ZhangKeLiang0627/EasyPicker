#include "picker_proto.h"

#include "picker_gripper.h"

#include <cctype>
#include <cstdio>
#include <cstring>

namespace picker
{
    namespace proto
    {
        namespace
        {
            LineSink sink = nullptr;

            constexpr size_t kKeywordMax = 16;
            constexpr size_t kPayloadMax = 96;
            constexpr size_t kReplyMax = 120;

            void respond(const char* _text)
            {
                if (sink != nullptr)
                {
                    sink(_text);
                }
            }

            void readKeyword(const char* _line, char* _keyword, size_t _size)
            {
                size_t written = 0;
                for (size_t i = 1; _line[i] != '\0' && _line[i] != ' ' && _line[i] != ','; ++i)
                {
                    if (written + 1 >= _size)
                    {
                        break;
                    }
                    _keyword[written++] = static_cast<char>(toupper(static_cast<unsigned char>(_line[i])));
                }
                _keyword[written] = '\0';
            }

            void handleControl(const char* _keyword)
            {
                if (strcmp(_keyword, "START") == 0)
                {
                    gripper::start();
                    respond("Started ok");
                    return;
                }
                if (strcmp(_keyword, "STOP") == 0)
                {
                    gripper::stop();
                    respond("Stopped ok");
                    return;
                }
                if (strcmp(_keyword, "DISABLE") == 0)
                {
                    gripper::stop();
                    respond("Disabled ok");
                    return;
                }
                respond("error unknown control");
            }

            void handleQuery(const char* _keyword)
            {
                if (strcmp(_keyword, "STATUS") == 0)
                {
                    char payload[kPayloadMax];
                    gripper::formatStatus(gripper::status(), payload, sizeof(payload));

                    char reply[kReplyMax];
                    snprintf(reply, sizeof(reply), "ok %s", payload);
                    respond(reply);
                    return;
                }
                respond("error unknown query");
            }

            void handleMotion()
            {
                respond("error motion not implemented");
            }
        }

        void begin(LineSink _sink)
        {
            sink = _sink;
        }

        bool handleLine(const char* _line)
        {
            if (_line == nullptr)
            {
                return false;
            }

            const char kind = _line[0];
            if (kind != '!' && kind != '#' && kind != '>')
            {
                return false;
            }

            char keyword[kKeywordMax];
            readKeyword(_line, keyword, sizeof(keyword));

            switch (kind)
            {
                case '!':
                    handleControl(keyword);
                    break;
                case '#':
                    handleQuery(keyword);
                    break;
                default:
                    handleMotion();
                    break;
            }
            return true;
        }
    }
}
