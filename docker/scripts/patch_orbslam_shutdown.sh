#!/bin/bash
# Patch ORB-SLAM3:
#   1. Restore thread wait loops in Shutdown() (needed for safe atlas save)
#   2. Make SaveAtlas() public in System.h (needed for Python binding)

set -e

SYSTEM_CC="/root/ORB_SLAM3/src/System.cc"

echo "Patching System.cc for atlas save/load..."

# 1. Uncomment the thread wait loops in Shutdown()
python3 -c "
with open('$SYSTEM_CC', 'r') as f:
    src = f.read()

old = '''    cout << \"Shutdown\" << endl;

    mpLocalMapper->RequestFinish();
    mpLoopCloser->RequestFinish();
    /*if(mpViewer)
    {
        mpViewer->RequestFinish();
        while(!mpViewer->isFinished())
            usleep(5000);
    }*/

    // Wait until all thread have effectively stopped
    /*while(!mpLocalMapper->isFinished() || !mpLoopCloser->isFinished() || mpLoopCloser->isRunningGBA())
    {
        if(!mpLocalMapper->isFinished())
            cout << \"mpLocalMapper is not finished\" << endl;*/
        /*if(!mpLoopCloser->isFinished())
            cout << \"mpLoopCloser is not finished\" << endl;
        if(mpLoopCloser->isRunningGBA()){
            cout << \"mpLoopCloser is running GBA\" << endl;
            cout << \"break anyway...\" << endl;
            break;
        }*/
        /*usleep(5000);
    }*/'''

new = '''    cout << \"Shutdown\" << endl;

    mpLocalMapper->RequestFinish();
    mpLoopCloser->RequestFinish();

    // Wait until all threads have effectively stopped
    int wait_count = 0;
    while(!mpLocalMapper->isFinished() || !mpLoopCloser->isFinished() || mpLoopCloser->isRunningGBA())
    {
        if(wait_count++ % 200 == 0)
            cout << \"Waiting for threads to finish...\" << endl;
        usleep(5000);
    }
    cout << \"All threads finished.\" << endl;'''

if old in src:
    src = src.replace(old, new)
    with open('$SYSTEM_CC', 'w') as f:
        f.write(src)
    print('Patched Shutdown() thread wait loops')
else:
    print('Shutdown() already patched or not found')
"

# 2. Make SaveAtlas() public in System.h
SYSTEM_H="/root/ORB_SLAM3/include/System.h"
python3 -c "
with open('$SYSTEM_H', 'r') as f:
    src = f.read()

# Move SaveAtlas declaration from private to public by adding a public declaration
# ORB-SLAM3 keeps SaveAtlas private; we expose it so Python bindings can call it
if 'void SaveAtlas(int type);' not in src:
    # Find the public: section and insert SaveAtlas there
    src = src.replace(
        'void SaveCurrentSessionMap();',
        'void SaveCurrentSessionMap();\n    void SaveAtlas(int type);'
    )
    if 'void SaveAtlas(int type);' in src:
        with open('$SYSTEM_H', 'w') as f:
            f.write(src)
        print('Patched System.h: SaveAtlas declared public')
    else:
        print('WARNING: Could not find insertion point in System.h — SaveAtlas may already be accessible or signature differs')
else:
    print('System.h already has public SaveAtlas declaration')
"

echo "Done. Rebuild will happen with other patches."
