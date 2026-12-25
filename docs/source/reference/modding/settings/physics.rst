Physics Settings
################

.. omw-setting::
   :title: async num threads
   :type: int
   :range: ≥ 0
   :default: 1
   :location: :bdg-success:`Launcher > Settings > Gameplay`

   Number of threads spawned for physics updates (processing actor movement) in the background.
   A value of 0 means physics update runs in the main thread.
   No more threads are used than the processor can run at the same time.

.. omw-setting::
   :title: lineofsight keep inactive cache
   :type: int
   :range: ≥ -1
   :default: 0

   Duration (in frames) to keep line-of-sight request results cached.
   Line of sight determines if two actors can see each other, used by AI and scripts.
   0 means cache only for current frame (multiple requests in same frame hit cache).
   Values > 0 keep cache warm for given frame count even without repeated requests.
   If async num threads is 0, this setting is forced to 0.
   A request that is not in the cache is always fulfilled immediately.

.. omw-setting::
   :title: enable dynamic objects
   :type: boolean
   :range: true, false
   :default: true
   :location: :bdg-info:`In Game > Options > Physics`

   Miscellaneous items and ingredients fall, roll and can be pushed. Gold is not affected.
   Hold the activate key to grab an item and tap it to pick the item up.
   Items that lie in a cell when it is loaded stay in place until something touches them.
   The shape used for collisions is set by the file ``collision-shapes.yaml``, see below.

.. omw-setting::
   :title: enable buoyancy
   :type: boolean
   :range: true, false
   :default: true
   :location: :bdg-info:`In Game > Options > Physics`

   Dynamic objects that are light for their size float in water and heavy ones sink slowly.
   If this is off, they fall through water as if it were air.
   This has no effect if enable dynamic objects is false.

.. omw-setting::
   :title: enable ragdoll
   :type: boolean
   :range: true, false
   :default: false
   :location: :bdg-info:`In Game > Options > Physics`

   Actors collapse when they die instead of playing a death animation, and their bodies can be grabbed.
   This is experimental and works best for human-like bodies.
   Actors without a bone called ``Bip01 Pelvis`` keep their death animation.

Collision shapes of dynamic objects
###################################

Dynamic objects collide as a box, sphere, capsule or cylinder around the model, not as the model itself.
The shapes are set in ``collision-shapes.yaml`` in the data files. A mod can replace this file.

.. code-block:: yaml

   patterns:
     - pattern: "misc_com_bottle_*"
       shape: cylinder
   items:
     ingred_pearl_01: sphere

The names are record IDs, and upper and lower case are the same.
An entry in ``items`` wins over all patterns. The patterns are tried in order, and the first one that fits is used.
In a pattern ``*`` stands for any text and ``?`` for any one character.
Items that are not listed get a box, and so do entries with an unknown shape name.
