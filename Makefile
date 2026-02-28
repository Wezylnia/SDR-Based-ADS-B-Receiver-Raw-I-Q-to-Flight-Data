CXX    = g++
TARGET = flightradar.exe

SRCDIR = src
INCDIR = include
OBJDIR = build

SRCS = $(SRCDIR)/main.cpp \
       $(SRCDIR)/sdr.cpp \
       $(SRCDIR)/dsp.cpp \
       $(SRCDIR)/adsb.cpp \
       $(SRCDIR)/aircraft.cpp \
       $(SRCDIR)/api_server.cpp

OBJS = $(patsubst $(SRCDIR)/%.cpp, $(OBJDIR)/%.o, $(SRCS))

CXXFLAGS = -std=c++17 -Wall -Wextra -O2 -I$(INCDIR) -MMD -MP
LIBS     = -lrtlsdr -lws2_32 -lm

DEPS = $(OBJS:.o=.d)

$(TARGET): $(OBJS)
	$(CXX) -o $@ $^ $(LIBS)

$(OBJDIR)/%.o: $(SRCDIR)/%.cpp | $(OBJDIR)
	$(CXX) $(CXXFLAGS) -c -o $@ $<

$(OBJDIR):
	cmd /c if not exist $(OBJDIR) mkdir $(OBJDIR)

clean:
	cmd /c if exist $(OBJDIR) rmdir /S /Q $(OBJDIR)
	cmd /c if exist $(TARGET) del /Q $(TARGET)

-include $(DEPS)

.PHONY: clean
