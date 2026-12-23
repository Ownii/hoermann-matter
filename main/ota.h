// Updates over HTTP (POST /ota), rollback of an update that does not work, and factory reset with
// the BOOT button.
#pragma once

// Call first in app_main(): a new image that hangs or crashes later during start-up is rolled back.
void ota_start();

// Call at the end of app_main(). A new image is only kept if start-up gets this far.
void ota_server_start();

// A new image is only kept once both stay up.
void ota_note_wifi(bool up);
void ota_note_matter(bool up);
