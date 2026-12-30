Ground Station source files (renamed so Gmail does not block the attachment)
========================================================================
index.html in the parent folder is the complete website - you do NOT need
anything in this folder to open or use the ground station.

These are the maintainer sources. To rebuild index.html with Node.js:
  1. rename  app_js.txt   -> app.js
              build_js.txt -> build.js
              test_js.txt  -> test.js
  2. run:  node build.js      (inlines style.css + app.js into ../index.html)
  3. run:  node test.js       (30 logic tests)
