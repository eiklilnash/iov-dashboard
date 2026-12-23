# IoV Safe Speed: setup

1. Firebase Console: create a project and a Realtime Database (Singapore, locked mode). Copy the database URL.
2. Security > Authentication > Sign-in method: enable Email/password. In Users, add one user and copy its UID.
3. Realtime Database > Rules: paste database.rules.json, replace PASTE_USER_UID in 4 places, then Publish.
4. Project settings > General > Your apps: add a Web app and copy apiKey and projectId.
5. ESP32: fill in SETTINGS in IoV_LiDAR_Firebase.ino and upload. Libraries: Adafruit GFX, Adafruit SSD1306.
6. Dashboard: fill in iov-dashboard/firebase-config.js, then upload the files in that folder to GitHub.

## OLED status
- No WiFi: check hotspot name, password and 2.4 GHz
- Login failed: check API key, email, password and Email/password sign-in
- Send failed: check database URL, Rules and UID
- Firebase OK: data is being sent

## Security
- The firmware contains your WiFi and Firebase passwords. Never upload it to a public repo.
- The ESP32 encrypts traffic but does not verify the server certificate (setInsecure). Fine for a prototype, not for production.

## Server
- py -m http.server 8000