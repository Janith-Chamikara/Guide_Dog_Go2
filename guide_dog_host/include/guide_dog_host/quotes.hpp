#pragma once

#include <string>

// Everything the robot says in host mode, by state, in one place to edit.
// {destination} is replaced by destination_name and {name} by the
// recognised person's name (config/host_mission.yaml), through fill_quote().
//
// The lines go to tts_node, whose default voice (gTTS) sends the text of each
// new line to Google, and each line is kept as a clip on the robot. With
// speak_names on, that includes the greeting with the person's name.
//
// States with no line of their own clear the waiting one (clear_announcement)
// so an earlier state's line does not play late.

// IDLE: on entry
inline constexpr char kIdleQuote[] =
  "I am ready. Send the start request and I will go to my place.";

// GO_HOME (after the start request) and RETURN (after a visit)
inline constexpr char kGoHomeQuote[] = "I am going to my place.";
inline constexpr char kReturnQuote[] = "I am going back to my place.";
inline constexpr char kStationFailedQuote[] =
  "I cannot reach my place. Please help me, I will wait here.";

// WATCH: once on arriving at the station (not after a false alarm)
inline constexpr char kWatchQuote[] =
  "I am at my place. Come to me if you would like me to take you to {destination}.";

// ORIENT: turning to a LiDAR candidate. Neutral on purpose: it may be a
// coat stand, which the camera has not ruled out yet.
inline constexpr char kOrientQuote[] = "Is someone there?";

// APPROACH: walking towards a person the camera has confirmed
inline constexpr char kApproachQuote[] = "Hello! I am coming to you.";

// ALIGN: facing the person; asks them to look, which helps the face check
inline constexpr char kAlignQuote[] = "Hi there! Please look at me for a moment.";

// IDENTIFY: says that the face is being checked (people should know)
inline constexpr char kIdentifyQuote[] = "Let me see if I know you.";

// GREET: with a recognised name (speak_names on), or without
inline constexpr char kGreetNamed[] =
  "Hello {name}! Please follow me, I will take you to {destination}. Stay close behind me.";
inline constexpr char kGreetUnnamed[] =
  "Hello! Please follow me, I will take you to {destination}. Stay close behind me.";

// GUIDE: walking to the destination
inline constexpr char kGuideQuote[] = "Please follow me to {destination}.";

// ARRIVE: at the destination
inline constexpr char kArriveQuote[] =
  "We have arrived at {destination}. Have a nice day! I am going back to my place.";

// Every key in text replaced by value
inline void replace_all(std::string & text, const std::string & key, const std::string & value)
{
  for (std::size_t at = text.find(key); at != std::string::npos; at = text.find(key, at)) {
    text.replace(at, key.size(), value);
    at += value.size();
  }
}

// The line with {destination} and {name} filled in
inline std::string fill_quote(
  const std::string & quote, const std::string & destination, const std::string & name = "")
{
  std::string text = quote;
  replace_all(text, "{destination}", destination);
  replace_all(text, "{name}", name);
  return text;
}
