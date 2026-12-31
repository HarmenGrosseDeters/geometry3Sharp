canary right in 1 of 1 jobs, commits ['30f0a72335']
5182 files, 5179 repaired in both versions; the others: {'load_failed': 2, 'no_triangles': 1}

none: 2843 files, 11 differ
  today       crash 1, marked right 1, marked wrong 3, refused 8, unmarked not judged 41, unmarked right 2789
  two answers crash 1, marked right 9, marked undecided 2, marked wrong 1, refused 1, unmarked not judged 41, unmarked right 2788
overlaps: 1614 files, 17 differ
  today       crash 2, marked inside 1, marked not judged 1, marked right 16, marked undecided 1, marked wrong 20, refused 6, timeout 2, unmarked inside 1, unmarked not judged 95, unmarked right 1464, unmarked undecided 2, unmarked wrong 3
  two answers crash 2, marked inside 3, marked not judged 1, marked right 22, marked undecided 2, marked wrong 17, refused 1, timeout 3, unmarked inside 1, unmarked not judged 94, unmarked right 1463, unmarked undecided 2, unmarked wrong 3
small_holes: 419 files, 12 differ
  today       crash 1, marked inside 1, marked not judged 1, marked right 5, marked undecided 3, marked wrong 6, refused 2, timeout 1, unmarked inside 2, unmarked not judged 32, unmarked right 360, unmarked undecided 4, unmarked wrong 1
  two answers crash 1, marked inside 3, marked not judged 1, marked right 5, marked undecided 5, marked wrong 5, timeout 1, unmarked inside 2, unmarked not judged 32, unmarked right 360, unmarked undecided 3, unmarked wrong 1
large_hole: 83 files, 17 differ
  today       marked inside 7, marked right 1, marked undecided 1, marked wrong 11, refused 3, timeout 4, unmarked inside 3, unmarked right 41, unmarked undecided 8, unmarked wrong 4
  two answers marked inside 9, marked right 3, marked undecided 6, marked wrong 4, refused 1, timeout 5, unmarked inside 3, unmarked right 40, unmarked undecided 8, unmarked wrong 4
turned_small: 184 files, 25 differ
  today       marked inside 2, marked right 9, marked undecided 3, marked wrong 12, refused 5, timeout 6, unmarked inside 13, unmarked not judged 4, unmarked right 125, unmarked undecided 5
  two answers marked inside 2, marked right 18, marked undecided 7, marked wrong 7, timeout 4, unmarked inside 13, unmarked not judged 4, unmarked right 124, unmarked undecided 5
turned: 36 files, 13 differ
  today       crash 1, marked inside 1, marked not judged 1, marked wrong 11, refused 3, timeout 1, unmarked inside 8, unmarked right 10
  two answers crash 1, marked inside 3, marked not judged 2, marked right 1, marked undecided 4, marked wrong 6, refused 1, timeout 1, unmarked inside 8, unmarked right 9
all: 5179 files, 95 differ
  today       crash 5, marked inside 12, marked not judged 3, marked right 32, marked undecided 8, marked wrong 63, refused 27, timeout 14, unmarked inside 27, unmarked not judged 172, unmarked right 4789, unmarked undecided 19, unmarked wrong 8
  two answers crash 5, marked inside 20, marked not judged 4, marked right 58, marked undecided 26, marked wrong 40, refused 4, timeout 14, unmarked inside 27, unmarked not judged 171, unmarked right 4784, unmarked undecided 18, unmarked wrong 8
robust: time 32188 s, median 0.8 s, above 20 s 336, above 120 s 35, largest memory 4077 MB
two: time 34292 s, median 0.9 s, above 20 s 362, above 120 s 45, largest memory 4075 MB

faults of results: Counter()
differing files, today -> two answers:
    12  refused -> marked right
    11  timeout -> timeout
    10  marked wrong -> marked undecided
     7  unmarked right -> marked right
     7  refused -> marked undecided
     6  marked wrong -> marked inside
     6  marked wrong -> marked right
     5  crash -> crash
     4  marked right -> marked right
     4  marked undecided -> marked undecided
     3  marked wrong -> marked wrong
     3  refused -> marked inside
     2  marked wrong -> timeout
     2  refused -> marked wrong
     1  unmarked not judged -> timeout
     1  timeout -> marked not judged
     1  unmarked undecided -> unmarked undecided
     1  unmarked undecided -> marked undecided
     1  marked inside -> marked right
     1  timeout -> marked undecided
     1  marked inside -> marked inside
     1  marked wrong -> refused
     1  refused -> refused
     1  marked right -> marked undecided
     1  marked undecided -> unmarked right
     1  timeout -> unmarked right
     1  marked undecided -> marked right
unmarked results that differ: 42293, 376252, 101952, 95774, 39644, 55928, 49885, 73429, 50270, 60816, 48045, 60458
today an unrefused exact result, two answers something else: 376252, 50270, 60816
