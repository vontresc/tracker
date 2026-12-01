Build two software packages for the t-beams we currenlty have.

This will be a scratch build, and we can ignore the previously installed softRf code.

I want to build a GPS Tracker. One t-beam will transmit the GPS location, and other telemetry to the second t-beam. This second t-beam should have a web page accessible through wifi to display location, and map data for the location of the telemtry dongle.

Design a direct communication protocol between the two t-beams using legal frequencies.

GPS Tracker

The gps tracker shall transmit location to the base station. The telemetry protocaol should be able to send the following If available.
    GPS Location
    Speed
    Velocity Vector
    Attitude
    Barometric altitude/pressure
    ID

Tracker configuration should be accessible through a web interface hosted on the source wifi.

Tracker Base Station

The base station will receive Telemetry from the tracker. We should consider the option of multiple trackers boradcasting at the same time.

Telemetry is to be displayed in a web page hosted on the Wifi network on the t-beam. 

The screen on the t-beam base station shall display the azimuth, altitude, and distance to the tracker being received.
