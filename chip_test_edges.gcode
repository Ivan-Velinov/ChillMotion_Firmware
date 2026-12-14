; 5-Bar Linkage Chip Testing G-Code (X=Left deg, Y=Right deg)
; Geometry: Wide-base crossed lower arms (D=310.0, L1=258.5, L2=172.0 mm)
; Prerequisite: Set $1=255 (lock motors) and $100/$101=8.889 (1/16 step)
G21 ; Units (mapped to degrees via $100/$101)
G90 ; Absolute positioning
G92 X-18.548 Y198.548 ; Define current home pose angles

; --- Move to Waypoint 1: (10.0, 64.3) mm ---
G1 X-18.903 Y198.179 F600.0
G1 X-19.243 Y197.794 F600.0
G1 X-19.570 Y197.393 F600.0
G1 X-19.883 Y196.976 F600.0
G1 X-20.183 Y196.542 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 2: (20.0, 64.3) mm ---
G1 X-20.470 Y196.090 F600.0
G1 X-20.745 Y195.620 F600.0
G1 X-21.007 Y195.132 F600.0
G1 X-21.259 Y194.624 F600.0
G1 X-21.498 Y194.095 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 3: (30.0, 64.3) mm ---
G1 X-21.727 Y193.546 F600.0
G1 X-21.945 Y192.975 F600.0
G1 X-22.153 Y192.382 F600.0
G1 X-22.351 Y191.765 F600.0
G1 X-22.538 Y191.123 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 4: (40.0, 74.3) mm ---
G1 X-22.305 Y190.350 F600.0
G1 X-22.071 Y189.574 F600.0
G1 X-21.837 Y188.794 F600.0
G1 X-21.602 Y188.012 F600.0
G1 X-21.366 Y187.228 F600.0
G1 X-21.130 Y186.441 F600.0
G1 X-20.893 Y185.653 F600.0
G1 X-20.656 Y184.864 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 5: (50.0, 74.3) mm ---
G1 X-20.802 Y184.096 F600.0
G1 X-20.940 Y183.301 F600.0
G1 X-21.070 Y182.478 F600.0
G1 X-21.192 Y181.625 F600.0
G1 X-21.306 Y180.741 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 6: (60.0, 74.3) mm ---
G1 X-21.413 Y179.826 F600.0
G1 X-21.512 Y178.877 F600.0
G1 X-21.605 Y177.894 F600.0
G1 X-21.690 Y176.876 F600.0
G1 X-21.768 Y175.821 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 7: (70.0, 84.3) mm ---
G1 X-21.497 Y174.923 F600.0
G1 X-21.227 Y174.030 F600.0
G1 X-20.956 Y173.143 F600.0
G1 X-20.685 Y172.261 F600.0
G1 X-20.413 Y171.387 F600.0
G1 X-20.141 Y170.519 F600.0
G1 X-19.869 Y169.659 F600.0
G1 X-19.596 Y168.806 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 8: (80.0, 94.3) mm ---
G1 X-19.324 Y167.962 F600.0
G1 X-19.050 Y167.126 F600.0
G1 X-18.776 Y166.300 F600.0
G1 X-18.502 Y165.482 F600.0
G1 X-18.227 Y164.674 F600.0
G1 X-17.952 Y163.876 F600.0
G1 X-17.677 Y163.088 F600.0
G1 X-17.400 Y162.310 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 9: (90.0, 94.3) mm ---
G1 X-17.430 Y161.165 F600.0
G1 X-17.453 Y159.993 F600.0
G1 X-17.471 Y158.795 F600.0
G1 X-17.484 Y157.571 F600.0
G1 X-17.491 Y156.321 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 10: (100.0, 104.3) mm ---
G1 X-17.202 Y155.582 F600.0
G1 X-16.912 Y154.856 F600.0
G1 X-16.622 Y154.144 F600.0
G1 X-16.332 Y153.445 F600.0
G1 X-16.040 Y152.759 F600.0
G1 X-15.748 Y152.086 F600.0
G1 X-15.456 Y151.425 F600.0
G1 X-15.162 Y150.777 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 11: (110.0, 114.3) mm ---
G1 X-14.868 Y150.141 F600.0
G1 X-14.574 Y149.517 F600.0
G1 X-14.278 Y148.905 F600.0
G1 X-13.982 Y148.304 F600.0
G1 X-13.684 Y147.714 F600.0
G1 X-13.386 Y147.134 F600.0
G1 X-13.087 Y146.565 F600.0
G1 X-12.787 Y146.007 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 12: (110.0, 124.3) mm ---
G1 X-12.341 Y146.188 F600.0
G1 X-11.894 Y146.349 F600.0
G1 X-11.448 Y146.489 F600.0
G1 X-11.002 Y146.612 F600.0
G1 X-10.556 Y146.719 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 13: (120.0, 134.3) mm ---
G1 X-10.259 Y146.185 F600.0
G1 X-9.961 Y145.660 F600.0
G1 X-9.662 Y145.143 F600.0
G1 X-9.362 Y144.632 F600.0
G1 X-9.060 Y144.129 F600.0
G1 X-8.757 Y143.633 F600.0
G1 X-8.453 Y143.144 F600.0
G1 X-8.148 Y142.661 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 14: (130.0, 144.3) mm ---
G1 X-7.841 Y142.185 F600.0
G1 X-7.532 Y141.715 F600.0
G1 X-7.222 Y141.251 F600.0
G1 X-6.911 Y140.793 F600.0
G1 X-6.598 Y140.340 F600.0
G1 X-6.283 Y139.893 F600.0
G1 X-5.967 Y139.452 F600.0
G1 X-5.649 Y139.015 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 15: (130.0, 154.3) mm ---
G1 X-5.211 Y139.130 F600.0
G1 X-4.772 Y139.231 F600.0
G1 X-4.333 Y139.319 F600.0
G1 X-3.893 Y139.396 F600.0
G1 X-3.454 Y139.462 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 16: (130.0, 164.3) mm ---
G1 X-3.014 Y139.517 F600.0
G1 X-2.573 Y139.561 F600.0
G1 X-2.132 Y139.596 F600.0
G1 X-1.691 Y139.622 F600.0
G1 X-1.249 Y139.639 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 17: (140.0, 174.3) mm ---
G1 X-0.929 Y139.212 F600.0
G1 X-0.606 Y138.788 F600.0
G1 X-0.281 Y138.368 F600.0
G1 X0.046 Y137.952 F600.0
G1 X0.376 Y137.539 F600.0
G1 X0.709 Y137.129 F600.0
G1 X1.044 Y136.723 F600.0
G1 X1.382 Y136.320 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 18: (140.0, 184.3) mm ---
G1 X1.828 Y136.332 F600.0
G1 X2.275 Y136.336 F600.0
G1 X2.723 Y136.333 F600.0
G1 X3.172 Y136.323 F600.0
G1 X3.622 Y136.306 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 19: (140.0, 194.3) mm ---
G1 X4.073 Y136.282 F600.0
G1 X4.525 Y136.251 F600.0
G1 X4.978 Y136.214 F600.0
G1 X5.433 Y136.171 F600.0
G1 X5.888 Y136.123 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 20: (140.0, 204.3) mm ---
G1 X6.345 Y136.068 F600.0
G1 X6.803 Y136.008 F600.0
G1 X7.263 Y135.942 F600.0
G1 X7.724 Y135.872 F600.0
G1 X8.187 Y135.796 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 21: (140.0, 214.3) mm ---
G1 X8.651 Y135.715 F600.0
G1 X9.117 Y135.629 F600.0
G1 X9.585 Y135.538 F600.0
G1 X10.054 Y135.443 F600.0
G1 X10.526 Y135.344 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 22: (140.0, 224.3) mm ---
G1 X10.999 Y135.240 F600.0
G1 X11.474 Y135.131 F600.0
G1 X11.952 Y135.019 F600.0
G1 X12.432 Y134.902 F600.0
G1 X12.914 Y134.781 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 23: (140.0, 234.3) mm ---
G1 X13.399 Y134.656 F600.0
G1 X13.886 Y134.528 F600.0
G1 X14.376 Y134.395 F600.0
G1 X14.869 Y134.259 F600.0
G1 X15.365 Y134.119 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 24: (130.0, 244.3) mm ---
G1 X15.591 Y134.328 F600.0
G1 X15.819 Y134.531 F600.0
G1 X16.049 Y134.729 F600.0
G1 X16.282 Y134.922 F600.0
G1 X16.516 Y135.109 F600.0
G1 X16.752 Y135.292 F600.0
G1 X16.991 Y135.469 F600.0
G1 X17.231 Y135.641 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 25: (130.0, 254.3) mm ---
G1 X17.732 Y135.460 F600.0
G1 X18.236 Y135.277 F600.0
G1 X18.744 Y135.090 F600.0
G1 X19.256 Y134.900 F600.0
G1 X19.771 Y134.707 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 26: (130.0, 264.3) mm ---
G1 X20.291 Y134.512 F600.0
G1 X20.815 Y134.313 F600.0
G1 X21.344 Y134.112 F600.0
G1 X21.877 Y133.907 F600.0
G1 X22.416 Y133.700 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 27: (120.0, 274.3) mm ---
G1 X22.662 Y133.826 F600.0
G1 X22.909 Y133.948 F600.0
G1 X23.159 Y134.065 F600.0
G1 X23.410 Y134.178 F600.0
G1 X23.664 Y134.286 F600.0
G1 X23.919 Y134.390 F600.0
G1 X24.176 Y134.489 F600.0
G1 X24.436 Y134.584 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 28: (110.0, 284.3) mm ---
G1 X24.697 Y134.675 F600.0
G1 X24.960 Y134.762 F600.0
G1 X25.225 Y134.844 F600.0
G1 X25.492 Y134.922 F600.0
G1 X25.761 Y134.996 F600.0
G1 X26.031 Y135.065 F600.0
G1 X26.304 Y135.131 F600.0
G1 X26.578 Y135.192 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 29: (110.0, 294.3) mm ---
G1 X27.132 Y134.924 F600.0
G1 X27.693 Y134.654 F600.0
G1 X28.261 Y134.382 F600.0
G1 X28.836 Y134.107 F600.0
G1 X29.420 Y133.829 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 30: (100.0, 304.3) mm ---
G1 X29.701 Y133.869 F600.0
G1 X29.984 Y133.906 F600.0
G1 X30.269 Y133.938 F600.0
G1 X30.556 Y133.966 F600.0
G1 X30.844 Y133.990 F600.0
G1 X31.135 Y134.010 F600.0
G1 X31.428 Y134.026 F600.0
G1 X31.723 Y134.038 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 31: (90.0, 314.3) mm ---
G1 X32.020 Y134.046 F600.0
G1 X32.319 Y134.050 F600.0
G1 X32.620 Y134.050 F600.0
G1 X32.923 Y134.046 F600.0
G1 X33.228 Y134.038 F600.0
G1 X33.535 Y134.026 F600.0
G1 X33.844 Y134.010 F600.0
G1 X34.156 Y133.990 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 32: (80.0, 314.3) mm ---
G1 X34.048 Y134.284 F600.0
G1 X33.950 Y134.576 F600.0
G1 X33.861 Y134.866 F600.0
G1 X33.781 Y135.152 F600.0
G1 X33.709 Y135.436 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 33: (70.0, 324.3) mm ---
G1 X34.029 Y135.396 F600.0
G1 X34.351 Y135.351 F600.0
G1 X34.675 Y135.303 F600.0
G1 X35.000 Y135.250 F600.0
G1 X35.328 Y135.193 F600.0
G1 X35.657 Y135.132 F600.0
G1 X35.989 Y135.067 F600.0
G1 X36.322 Y134.997 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 34: (60.0, 334.3) mm ---
G1 X36.657 Y134.924 F600.0
G1 X36.994 Y134.846 F600.0
G1 X37.334 Y134.763 F600.0
G1 X37.675 Y134.677 F600.0
G1 X38.018 Y134.585 F600.0
G1 X38.364 Y134.490 F600.0
G1 X38.712 Y134.390 F600.0
G1 X39.061 Y134.285 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 35: (50.0, 334.3) mm ---
G1 X39.014 Y134.513 F600.0
G1 X38.975 Y134.737 F600.0
G1 X38.944 Y134.959 F600.0
G1 X38.921 Y135.177 F600.0
G1 X38.904 Y135.392 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 36: (40.0, 334.3) mm ---
G1 X38.895 Y135.603 F600.0
G1 X38.892 Y135.812 F600.0
G1 X38.896 Y136.017 F600.0
G1 X38.906 Y136.219 F600.0
G1 X38.923 Y136.417 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 37: (30.0, 344.3) mm ---
G1 X39.282 Y136.272 F600.0
G1 X39.643 Y136.122 F600.0
G1 X40.006 Y135.967 F600.0
G1 X40.371 Y135.807 F600.0
G1 X40.738 Y135.641 F600.0
G1 X41.107 Y135.471 F600.0
G1 X41.477 Y135.295 F600.0
G1 X41.850 Y135.113 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 38: (20.0, 344.3) mm ---
G1 X41.878 Y135.277 F600.0
G1 X41.912 Y135.436 F600.0
G1 X41.952 Y135.593 F600.0
G1 X41.998 Y135.745 F600.0
G1 X42.050 Y135.893 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 39: (10.0, 344.3) mm ---
G1 X42.107 Y136.038 F600.0
G1 X42.169 Y136.178 F600.0
G1 X42.237 Y136.314 F600.0
G1 X42.310 Y136.447 F600.0
G1 X42.388 Y136.575 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 40: (0.0, 344.3) mm ---
G1 X42.470 Y136.699 F600.0
G1 X42.558 Y136.818 F600.0
G1 X42.650 Y136.933 F600.0
G1 X42.748 Y137.044 F600.0
G1 X42.849 Y137.151 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 41: (-10.0, 344.3) mm ---
G1 X42.956 Y137.252 F600.0
G1 X43.067 Y137.350 F600.0
G1 X43.182 Y137.442 F600.0
G1 X43.301 Y137.530 F600.0
G1 X43.425 Y137.612 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 42: (-20.0, 344.3) mm ---
G1 X43.553 Y137.690 F600.0
G1 X43.686 Y137.763 F600.0
G1 X43.822 Y137.831 F600.0
G1 X43.962 Y137.893 F600.0
G1 X44.107 Y137.950 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 43: (-30.0, 344.3) mm ---
G1 X44.255 Y138.002 F600.0
G1 X44.407 Y138.048 F600.0
G1 X44.564 Y138.088 F600.0
G1 X44.723 Y138.122 F600.0
G1 X44.887 Y138.150 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 44: (-40.0, 334.3) mm ---
G1 X44.705 Y138.523 F600.0
G1 X44.529 Y138.893 F600.0
G1 X44.359 Y139.262 F600.0
G1 X44.193 Y139.629 F600.0
G1 X44.033 Y139.994 F600.0
G1 X43.878 Y140.357 F600.0
G1 X43.728 Y140.718 F600.0
G1 X43.583 Y141.077 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 45: (-50.0, 334.3) mm ---
G1 X43.781 Y141.094 F600.0
G1 X43.983 Y141.104 F600.0
G1 X44.188 Y141.108 F600.0
G1 X44.397 Y141.105 F600.0
G1 X44.608 Y141.096 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 46: (-60.0, 334.3) mm ---
G1 X44.823 Y141.079 F600.0
G1 X45.041 Y141.056 F600.0
G1 X45.263 Y141.025 F600.0
G1 X45.487 Y140.986 F600.0
G1 X45.715 Y140.939 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 47: (-70.0, 324.3) mm ---
G1 X45.610 Y141.288 F600.0
G1 X45.510 Y141.636 F600.0
G1 X45.415 Y141.982 F600.0
G1 X45.323 Y142.325 F600.0
G1 X45.237 Y142.666 F600.0
G1 X45.154 Y143.006 F600.0
G1 X45.076 Y143.343 F600.0
G1 X45.003 Y143.678 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 48: (-80.0, 314.3) mm ---
G1 X44.933 Y144.011 F600.0
G1 X44.868 Y144.343 F600.0
G1 X44.807 Y144.672 F600.0
G1 X44.750 Y145.000 F600.0
G1 X44.697 Y145.325 F600.0
G1 X44.649 Y145.649 F600.0
G1 X44.604 Y145.971 F600.0
G1 X44.564 Y146.291 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 49: (-90.0, 314.3) mm ---
G1 X44.848 Y146.219 F600.0
G1 X45.134 Y146.139 F600.0
G1 X45.424 Y146.050 F600.0
G1 X45.716 Y145.952 F600.0
G1 X46.010 Y145.844 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 50: (-100.0, 304.3) mm ---
G1 X45.990 Y146.156 F600.0
G1 X45.974 Y146.465 F600.0
G1 X45.962 Y146.772 F600.0
G1 X45.954 Y147.077 F600.0
G1 X45.950 Y147.380 F600.0
G1 X45.950 Y147.681 F600.0
G1 X45.954 Y147.980 F600.0
G1 X45.962 Y148.277 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 51: (-110.0, 294.3) mm ---
G1 X45.974 Y148.572 F600.0
G1 X45.990 Y148.865 F600.0
G1 X46.010 Y149.156 F600.0
G1 X46.034 Y149.444 F600.0
G1 X46.062 Y149.731 F600.0
G1 X46.094 Y150.016 F600.0
G1 X46.131 Y150.299 F600.0
G1 X46.171 Y150.580 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 52: (-110.0, 284.3) mm ---
G1 X45.893 Y151.164 F600.0
G1 X45.618 Y151.739 F600.0
G1 X45.346 Y152.307 F600.0
G1 X45.076 Y152.868 F600.0
G1 X44.808 Y153.422 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 53: (-120.0, 274.3) mm ---
G1 X44.869 Y153.696 F600.0
G1 X44.935 Y153.969 F600.0
G1 X45.004 Y154.239 F600.0
G1 X45.078 Y154.508 F600.0
G1 X45.156 Y154.775 F600.0
G1 X45.238 Y155.040 F600.0
G1 X45.325 Y155.303 F600.0
G1 X45.416 Y155.564 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 54: (-130.0, 264.3) mm ---
G1 X45.511 Y155.824 F600.0
G1 X45.610 Y156.081 F600.0
G1 X45.714 Y156.336 F600.0
G1 X45.822 Y156.590 F600.0
G1 X45.935 Y156.841 F600.0
G1 X46.052 Y157.091 F600.0
G1 X46.174 Y157.338 F600.0
G1 X46.300 Y157.584 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 55: (-130.0, 254.3) mm ---
G1 X46.093 Y158.123 F600.0
G1 X45.888 Y158.656 F600.0
G1 X45.687 Y159.185 F600.0
G1 X45.488 Y159.709 F600.0
G1 X45.293 Y160.229 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 56: (-130.0, 244.3) mm ---
G1 X45.100 Y160.744 F600.0
G1 X44.910 Y161.256 F600.0
G1 X44.723 Y161.764 F600.0
G1 X44.540 Y162.268 F600.0
G1 X44.359 Y162.769 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 57: (-140.0, 234.3) mm ---
G1 X44.531 Y163.009 F600.0
G1 X44.708 Y163.248 F600.0
G1 X44.891 Y163.484 F600.0
G1 X45.078 Y163.718 F600.0
G1 X45.271 Y163.951 F600.0
G1 X45.469 Y164.181 F600.0
G1 X45.672 Y164.409 F600.0
G1 X45.881 Y164.635 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 58: (-140.0, 224.3) mm ---
G1 X45.741 Y165.131 F600.0
G1 X45.605 Y165.624 F600.0
G1 X45.472 Y166.114 F600.0
G1 X45.344 Y166.601 F600.0
G1 X45.219 Y167.086 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 59: (-140.0, 214.3) mm ---
G1 X45.098 Y167.568 F600.0
G1 X44.981 Y168.048 F600.0
G1 X44.869 Y168.526 F600.0
G1 X44.760 Y169.001 F600.0
G1 X44.656 Y169.474 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 60: (-140.0, 204.3) mm ---
G1 X44.557 Y169.946 F600.0
G1 X44.462 Y170.415 F600.0
G1 X44.371 Y170.883 F600.0
G1 X44.285 Y171.349 F600.0
G1 X44.204 Y171.813 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 61: (-140.0, 194.3) mm ---
G1 X44.128 Y172.276 F600.0
G1 X44.058 Y172.737 F600.0
G1 X43.992 Y173.197 F600.0
G1 X43.932 Y173.655 F600.0
G1 X43.877 Y174.112 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 62: (-140.0, 184.3) mm ---
G1 X43.829 Y174.567 F600.0
G1 X43.786 Y175.022 F600.0
G1 X43.749 Y175.475 F600.0
G1 X43.718 Y175.927 F600.0
G1 X43.694 Y176.378 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 63: (-140.0, 174.3) mm ---
G1 X43.677 Y176.828 F600.0
G1 X43.667 Y177.277 F600.0
G1 X43.664 Y177.725 F600.0
G1 X43.668 Y178.172 F600.0
G1 X43.680 Y178.618 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 64: (-130.0, 164.3) mm ---
G1 X43.277 Y178.956 F600.0
G1 X42.871 Y179.291 F600.0
G1 X42.461 Y179.624 F600.0
G1 X42.048 Y179.954 F600.0
G1 X41.632 Y180.281 F600.0
G1 X41.212 Y180.606 F600.0
G1 X40.788 Y180.929 F600.0
G1 X40.361 Y181.249 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 65: (-130.0, 154.3) mm ---
G1 X40.378 Y181.691 F600.0
G1 X40.404 Y182.132 F600.0
G1 X40.439 Y182.573 F600.0
G1 X40.483 Y183.014 F600.0
G1 X40.538 Y183.454 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 66: (-130.0, 144.3) mm ---
G1 X40.604 Y183.893 F600.0
G1 X40.681 Y184.333 F600.0
G1 X40.769 Y184.772 F600.0
G1 X40.870 Y185.211 F600.0
G1 X40.985 Y185.649 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 67: (-120.0, 134.3) mm ---
G1 X40.548 Y185.967 F600.0
G1 X40.107 Y186.283 F600.0
G1 X39.660 Y186.598 F600.0
G1 X39.207 Y186.911 F600.0
G1 X38.749 Y187.222 F600.0
G1 X38.285 Y187.532 F600.0
G1 X37.815 Y187.841 F600.0
G1 X37.339 Y188.148 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 68: (-110.0, 124.3) mm ---
G1 X36.856 Y188.453 F600.0
G1 X36.367 Y188.757 F600.0
G1 X35.871 Y189.060 F600.0
G1 X35.368 Y189.362 F600.0
G1 X34.857 Y189.662 F600.0
G1 X34.340 Y189.961 F600.0
G1 X33.815 Y190.259 F600.0
G1 X33.281 Y190.556 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 69: (-110.0, 114.3) mm ---
G1 X33.388 Y191.002 F600.0
G1 X33.511 Y191.448 F600.0
G1 X33.651 Y191.894 F600.0
G1 X33.812 Y192.341 F600.0
G1 X33.993 Y192.787 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 70: (-100.0, 104.3) mm ---
G1 X33.435 Y193.087 F600.0
G1 X32.866 Y193.386 F600.0
G1 X32.286 Y193.684 F600.0
G1 X31.696 Y193.982 F600.0
G1 X31.095 Y194.278 F600.0
G1 X30.483 Y194.574 F600.0
G1 X29.859 Y194.868 F600.0
G1 X29.223 Y195.162 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 71: (-90.0, 94.3) mm ---
G1 X28.575 Y195.456 F600.0
G1 X27.914 Y195.748 F600.0
G1 X27.241 Y196.040 F600.0
G1 X26.555 Y196.332 F600.0
G1 X25.856 Y196.622 F600.0
G1 X25.144 Y196.912 F600.0
G1 X24.418 Y197.202 F600.0
G1 X23.679 Y197.491 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 72: (-80.0, 94.3) mm ---
G1 X22.429 Y197.484 F600.0
G1 X21.205 Y197.471 F600.0
G1 X20.007 Y197.453 F600.0
G1 X18.835 Y197.430 F600.0
G1 X17.690 Y197.400 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 73: (-70.0, 84.3) mm ---
G1 X16.912 Y197.677 F600.0
G1 X16.124 Y197.952 F600.0
G1 X15.326 Y198.227 F600.0
G1 X14.518 Y198.502 F600.0
G1 X13.700 Y198.776 F600.0
G1 X12.874 Y199.050 F600.0
G1 X12.038 Y199.324 F600.0
G1 X11.194 Y199.596 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 74: (-60.0, 74.3) mm ---
G1 X10.341 Y199.869 F600.0
G1 X9.481 Y200.141 F600.0
G1 X8.613 Y200.413 F600.0
G1 X7.739 Y200.685 F600.0
G1 X6.857 Y200.956 F600.0
G1 X5.970 Y201.227 F600.0
G1 X5.077 Y201.497 F600.0
G1 X4.179 Y201.768 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 75: (-50.0, 74.3) mm ---
G1 X3.124 Y201.690 F600.0
G1 X2.106 Y201.605 F600.0
G1 X1.123 Y201.512 F600.0
G1 X0.174 Y201.413 F600.0
G1 X-0.741 Y201.306 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 76: (-40.0, 74.3) mm ---
G1 X-1.625 Y201.192 F600.0
G1 X-2.478 Y201.070 F600.0
G1 X-3.301 Y200.940 F600.0
G1 X-4.096 Y200.802 F600.0
G1 X-4.864 Y200.656 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 77: (-30.0, 64.3) mm ---
G1 X-5.653 Y200.893 F600.0
G1 X-6.441 Y201.130 F600.0
G1 X-7.228 Y201.366 F600.0
G1 X-8.012 Y201.602 F600.0
G1 X-8.794 Y201.837 F600.0
G1 X-9.574 Y202.071 F600.0
G1 X-10.350 Y202.305 F600.0
G1 X-11.123 Y202.538 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 78: (-20.0, 64.3) mm ---
G1 X-11.765 Y202.351 F600.0
G1 X-12.382 Y202.153 F600.0
G1 X-12.975 Y201.945 F600.0
G1 X-13.546 Y201.727 F600.0
G1 X-14.095 Y201.498 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 79: (-10.0, 64.3) mm ---
G1 X-14.624 Y201.259 F600.0
G1 X-15.132 Y201.007 F600.0
G1 X-15.620 Y200.745 F600.0
G1 X-16.090 Y200.470 F600.0
G1 X-16.542 Y200.183 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]

; --- Move to Waypoint 80: (0.0, 64.3) mm ---
G1 X-16.976 Y199.883 F600.0
G1 X-17.393 Y199.570 F600.0
G1 X-17.794 Y199.243 F600.0
G1 X-18.179 Y198.903 F600.0
G1 X-18.548 Y198.548 F600.0
G4 P0.15 ; Wait for arm to settle
; [Insert Z-probe lower command here]
G4 P2.00 ; Hold probe locked on pad
; [Insert Z-probe lift command here]
